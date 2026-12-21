"""MOD-01/02. One request = one feed, until the requester explicitly resets."""
import asyncio
from enum import IntEnum
from math import dist, isfinite
from random import Random
from time import monotonic

from gazebo_msgs.srv import GetEntityState, GetModelList, SetEntityState
from pymodbus.datastore import ModbusSequentialDataBlock, ModbusSlaveContext
from rclpy.callback_groups import ReentrantCallbackGroup

from .settings import BENCH, CFG, bearing_position, timeout


SERVICE_POLL_S = 0.002


class State(IntEnum):
    IDLE = 0
    MOVING = 1
    FAULT = 2
    DONE = 3


class Registers(ModbusSlaveContext):
    def __init__(self):
        super().__init__(hr=ModbusSequentialDataBlock(0, [0, 0]), zero_mode=True)
        self.armed = False
        self.estop = False
        self.sequence = 0

    def validate(self, fc_as_hex, address, count=1):
        if fc_as_hex == 3:
            return 0 <= address < 2 and 0 < count <= 2 - address
        return fc_as_hex in (6, 16) and address == 0 and count == 1

    @property
    def state(self):
        return State(self.getValues(3, 1, 1)[0])

    def transition(self, state):
        super().setValues(6, 1, [int(state)])

    def emergency(self, value):
        self.estop = value
        if value:
            self.armed = False
            self.transition(State.FAULT)

    def setValues(self, fc_as_hex, address, values):
        if not self.validate(fc_as_hex, address, len(values)) or fc_as_hex not in (6, 16):
            raise ValueError('Only reg[0] is writable')
        super().setValues(fc_as_hex, address, values)
        command = values[0]
        if self.estop or command not in (0, 1):
            self.armed = False
            self.transition(State.FAULT)
        elif command == 0:
            self.armed = self.state != State.MOVING
            self.transition(State.IDLE if self.armed else State.FAULT)
        elif self.armed and self.state == State.IDLE:
            self.armed = False
            self.sequence += 1
            self.transition(State.MOVING)
        elif self.state == State.IDLE:
            self.transition(State.FAULT)


async def call(client, request, budget):
    """Bound both discovery and response time even if the sim clock is paused."""
    deadline = monotonic() + min(budget, timeout('modbus_io'))
    future = None
    try:
        while monotonic() < deadline:
            if future is None and client.service_is_ready():
                future = client.call_async(request)
            if future is not None and future.done():
                result = future.result()
                if not result.success:
                    raise RuntimeError('Gazebo rejected entity request')
                return result
            await asyncio.sleep(SERVICE_POLL_S)
        raise TimeoutError('COM_TIMEOUT')
    finally:
        if future is not None and not future.done():
            future.cancel()


def staged_part(names, index):
    candidates = [(f'ut_{part}_{index}', part) for part in (*BENCH['bearings'], 'DUMMY_608')
                  if f'ut_{part}_{index}' in names]
    if len(candidates) != 1:
        raise RuntimeError('Expected one new part in the mixed conveyor fixture')
    return candidates[0]


def spawn_position(start, seed, index):
    """Offset the loose bearing only. A retry of the same serial gets the same pose."""
    dx, dy = (0., 0.) if seed == -1 else BENCH['spawn_half_range_m']
    radius = max(spec[1] for spec in BENCH['bearings'].values())/2
    clearance = radius + BENCH['pick_tolerance_m']
    if not (0 <= dx < BENCH['belt_width_m']/2-clearance and
            0 <= dy < BENCH['belt_end_margin_m']-clearance):
        raise RuntimeError('Invalid simulated belt entry range')
    if seed == -1:
        return start
    rng = Random(f'{seed}:{index}')
    x, y, z = start
    return x + rng.uniform(-dx, dx), y + rng.uniform(-dy, dy), z


class GazeboBelt:
    """Set the part down once, then drive only the contact surface. No pose forcing in transit."""
    def __init__(self, node, part, trial=0, *, route_feed=False, spawn_seed=-1):
        if spawn_seed < -1 or (spawn_seed != -1 and not route_feed):
            raise ValueError('A nonnegative spawn_seed requires a mixed conveyor')
        self.spawn_seed = spawn_seed
        self.trial = trial
        self.index = 0
        group = ReentrantCallbackGroup()
        self.move = node.create_client(SetEntityState, '/gazebo/set_entity_state', callback_group=group)
        self.read = node.create_client(GetEntityState, '/gazebo/get_entity_state', callback_group=group)
        self.models = None
        if route_feed:
            self.models = node.create_client(GetModelList, '/get_model_list', callback_group=group)
        self.start = bearing_position(0, part)
        self.goal = bearing_position(1, part)
        self.surface_z = self.start[2] - BENCH['bearings'][part][2]/2 - 0.002
        self.logger = node.get_logger()

    async def set_body(self, name, xyz, speed, deadline):
        request = SetEntityState.Request()
        request.state.name = name
        request.state.reference_frame = 'world'
        request.state.pose.orientation.w = 1.0
        pos = request.state.pose.position
        pos.x, pos.y, pos.z = xyz
        request.state.twist.linear.y = speed
        await call(self.move, request, deadline - monotonic())

    async def position(self, name, deadline):
        query = GetEntityState.Request(name=name, reference_frame='world')
        result = await call(self.read, query, deadline - monotonic())
        p = result.state.pose.position
        return p.x, p.y, p.z

    async def feed(self, active, duration, poll, deadline):
        if self.trial and self.index >= self.trial:
            raise RuntimeError('End of finite fixture. Relaunch for a new batch.')
        body = f'piece_{self.index}' if self.trial and self.index else 'bearing'
        if self.models:
            models = await call(self.models, GetModelList.Request(), deadline - monotonic())
            body, part = staged_part(models.model_names, self.index)
            proxy = '608ZZ' if part == 'DUMMY_608' else part
            self.start = bearing_position(0, proxy)
            self.goal = bearing_position(1, proxy)
            if not active():
                return
        x, y0, _ = self.start
        y1 = self.goal[1]
        speed = (y1-y0) / duration
        await self.set_body('tread', (x, y0, self.surface_z), 0., deadline)
        if not active():
            return
        entry = spawn_position(self.start, self.spawn_seed, self.index)
        # Predict the stop before moving. Neither sensor feedback nor the final
        # observation is used to choose the reference for the 3 mm transport check.
        expected = self.goal
        if self.spawn_seed != -1:
            dx, dy = entry[0]-x, entry[1]-y0
            expected = (self.goal[0]+dx, y1+dy, self.goal[2])
            self.logger.info(f'{body} spawn_seed={self.spawn_seed} '
                             f'dx_mm={dx*1000:.3f} dy_mm={dy*1000:.3f} expected_xyz={expected}')
        await self.set_body(body, entry, 0., deadline)
        await asyncio.sleep(poll)
        if not active():
            return
        y = y0

        async def drive():
            nonlocal y
            if not active():
                return
            await self.set_body('tread', (x, y, self.surface_z), speed, deadline)
            interval = poll/4
            fine = False
            while active():
                _, sample, _ = await self.position('tread', deadline)
                if not isfinite(sample):
                    raise RuntimeError('Invalid belt position')
                previous, y = y, sample
                # Reduce sampling jitter at the stop. Keep the commanded speed,
                # physical contact and final independent measurement unchanged.
                lead = speed*interval
                if self.models is not None and y1-y <= speed*poll:
                    interval = min(interval, SERVICE_POLL_S)
                    # A full sample includes the Gazebo RPC and the async sleep.
                    # Estimate its travel only after a fine sample. Bound the
                    # prediction by the old coarse step even if a reply is late.
                    lead = speed*interval
                    if fine:
                        lead = max(lead, min(y-previous, speed*poll/4))
                    fine = True
                if y >= y1 - lead:
                    break
                await asyncio.sleep(interval)

        # Modbus and emergency callbacks run on this loop. Do not wait for a
        # slow Gazebo response to issue zero speed for an interrupted step.
        motion = asyncio.create_task(drive())
        try:
            while active() and not motion.done():
                await asyncio.wait((motion,), timeout=SERVICE_POLL_S)
            if motion.done():
                motion.result()
        finally:
            motion.cancel()
            await asyncio.gather(motion, return_exceptions=True)
            await self.set_body('tread', (x, y, self.surface_z), 0., monotonic()+timeout('modbus_io'))
        if not active():
            return
        await asyncio.sleep(poll*2)
        actual = await self.position(body, deadline)
        # Stop or reset may have arrived while waiting for the last measurement.
        if not active():
            return
        error = dist(actual, expected)
        if self.spawn_seed != -1:
            self.logger.info(f'{body} nominal_delta_mm={dist(actual, self.goal)*1000:.3f} '
                             f'transport_error_mm={error*1000:.3f}')
        self.logger.info(f'contact feed: xyz={actual}, error={error*1000:.3f} mm')
        if not isfinite(error) or error > BENCH['pick_tolerance_m']:
            raise RuntimeError('Bearing outside pickup tolerance')
        self.index += 1


async def run_feeds(node, registers, belt):
    poll = BENCH['poll_ms'] / 1000
    conveyor = CFG['conveyor']
    duration = conveyor['step_pulses'] / conveyor['max_step_freq_hz']
    while node.context.ok():
        if registers.state != State.MOVING:
            await asyncio.sleep(poll / 2)
            continue
        step = registers.sequence
        deadline = monotonic() + timeout('conveyor_step')

        def active():
            return registers.state == State.MOVING and registers.sequence == step and node.context.ok()

        try:
            if belt:
                await belt.feed(active, duration, poll, deadline)
            else:
                end = monotonic() + duration
                while active() and monotonic() < end:
                    if monotonic() >= deadline:
                        raise TimeoutError('COM_TIMEOUT')
                    await asyncio.sleep(poll/2)
            if active():
                registers.transition(State.DONE)
                node.get_logger().info(f'feed {step} DONE')
        except (TimeoutError, RuntimeError) as error:
            if active():
                registers.transition(State.FAULT)
                node.get_logger().error(f'feed {step} FAULT: {error}')
