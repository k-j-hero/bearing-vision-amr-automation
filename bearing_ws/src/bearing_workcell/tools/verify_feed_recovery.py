"""F-A03 on loopback only. Own a private mock server for the duration of this probe."""
import argparse
import asyncio
from contextlib import suppress
from pathlib import Path
from time import monotonic
from types import SimpleNamespace
import logging

from pymodbus.client import ModbusTcpClient
from pymodbus.datastore import ModbusServerContext
from pymodbus.server import ModbusTcpServer

from bearing_workcell.check import feed
from bearing_workcell.conveyor import Registers, State, run_feeds
from bearing_workcell.evidence import dev_path, dump
from bearing_workcell.settings import BENCH, CFG, LOCAL, PORT, UNIT, local_only, timeout


def require(value, reason):
    if not value:
        raise RuntimeError(reason)


async def exercise(output):
    local_only()
    require(CFG['system']['mode']=='sim' and CFG['system']['exp_tag']=='dev_test'
            and LOCAL=='localhost', 'Simulation only')
    dev_path(output).mkdir()
    registers = Registers()
    server = ModbusTcpServer(ModbusServerContext(slaves={UNIT: registers}, single=False),
                             address=(LOCAL, PORT))
    io = timeout('modbus_io')
    deadline = timeout('conveyor_step')
    node = SimpleNamespace(context=SimpleNamespace(ok=lambda:True),
                           get_logger=lambda:logging.getLogger('mock_feed'))
    events = []
    worker = None
    clock = monotonic()

    def connection():
        return ModbusTcpClient(LOCAL,port=PORT,timeout=io,retries=0)

    client = connection()

    async def io_call(func, *args, **kwargs):
        return await asyncio.wait_for(asyncio.to_thread(func,*args,**kwargs), io)

    async def send(command):
        result = await io_call(client.write_register,0,command,slave=UNIT)
        require(not result.isError(),'COM_TIMEOUT: write')

    async def observe(label, request, expected, sequence):
        result = await io_call(client.read_holding_registers,0,2,slave=UNIT)
        require(not result.isError(),'COM_TIMEOUT: read')
        command, state = result.registers
        events.append(dict(stage=label,elapsed_ms=round(1000*(monotonic()-clock),2),
                           request=command,feedback=state,sequence=registers.sequence))
        dump(output/'observations.json',events)
        require(command==request and state==expected and registers.sequence==sequence,
                'Wrong request, state or duplicate feed at '+label)

    try:
        require(await asyncio.wait_for(server.listen(),io),'Mock port unavailable')
        worker = asyncio.create_task(run_feeds(node,registers,None))
        require(await io_call(client.connect),'COM_TIMEOUT: connect')
        await send(0)
        await observe('ready',0,State.IDLE,0)
        await send(1)
        await observe('first_step',1,State.MOVING,1)
        await send(1)
        await observe('duplicate_request',1,State.MOVING,1)
        client.close()
        end = monotonic()+deadline
        while registers.state == State.MOVING and monotonic()<end:
            await asyncio.sleep(BENCH['poll_ms']/1000)
        client = connection()
        require(await io_call(client.connect),'COM_TIMEOUT: reconnect')
        await observe('reconnect',1,State.DONE,1)
        require(await asyncio.wait_for(asyncio.to_thread(feed,client),deadline) is None,
                'Unexpected second feed after reconnect')
        await observe('ack_only',0,State.IDLE,1)
        await send(1)
        await observe('second_step',1,State.MOVING,2)
        await asyncio.sleep(BENCH['poll_ms']/1000)
        registers.emergency(True)
        await observe('immediate_fault',1,State.FAULT,2)
        await send(0)
        await send(1)
        await observe('stopped',1,State.FAULT,2)
        registers.emergency(False)
        await send(1)
        await observe('release_without_reset',1,State.FAULT,2)
        await send(0)
        await observe('explicit_reset',0,State.IDLE,2)
        duration = await asyncio.wait_for(asyncio.to_thread(feed,client),deadline+io)
        require(duration is not None and 0 < duration <= deadline,'Unexpected feed time')
        await observe('post_recovery',0,State.IDLE,3)
        require(not worker.done(), 'Mock feed worker stopped')
        print('PASS',len(events),'observations, new feed after reset',round(1000*duration),'ms')
    finally:
        client.close()
        if worker is not None:
            worker.cancel()
            with suppress(asyncio.CancelledError):
                await worker
        await asyncio.wait_for(server.shutdown(),io)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    asyncio.run(exercise(args.output))
