"""Ephemeral geometry for testing adapters before the shared CAD world exists."""
from math import atan2, hypot, pi
import xml.etree.ElementTree as ET

from .settings import ARM, BENCH, OFFSETS, SHARE, model, resolution


from .belt_view import add_belt_camera
from .overhead import add_overhead, camera_frames
from .handoff_fixture import add_handoff, pocket_walls
from .tray import T, TrayProfile, save_tray
from .geometry import NG_PLATE_HEIGHT_M, add_bearing, conveyor, shape, tag, vec


def world(compressed, directory, part, suction=True, loaded=False, closeup=False, trial_count=0,
          belt_camera=False, route_fixture=False, route_feed=False):
    if route_fixture and (suction or trial_count or loaded):
        raise ValueError('The route fixture requires empty team trays (tray:=reference)')
    if trial_count and not suction:
        raise ValueError('The moving handoff fixture requires tray:=suction')
    w, h = resolution(compressed)
    table = OFFSETS['table_height_abs']
    cx, cy, cz = OFFSETS['camera_d435i']
    root = ET.fromstring(f"""<sdf version="1.6"><world name="default">
      <physics name="ode" type="ode"><max_step_size>0.001</max_step_size><ode><solver><type>quick</type><iters>100</iters></solver>
      <constraints><contact_max_correcting_vel>0.02</contact_max_correcting_vel>
      <contact_surface_layer>0.00002</contact_surface_layer></constraints></ode></physics>
      <scene><ambient>0.52 0.52 0.52 1</ambient>
        <background>0.13 0.18 0.24 1</background><shadows>false</shadows></scene>
      <light type="directional" name="key"><direction>0.3 0.2 -1</direction>
        <diffuse>0.64 0.64 0.64 1</diffuse></light>
      <gui><camera name="overview"><pose>1.05 -0.84 1.13 0 0.52 2.36</pose></camera></gui>
      <plugin name="state" filename="libgazebo_ros_state.so">
        <ros><namespace>/gazebo</namespace></ros><update_rate>25</update_rate>
      </plugin>
      <model name="test_cell"><static>true</static><link name="worktable">
        <sensor name="color" type="camera">
          <pose>{cx} {cy} {table+cz} 0 {pi/2} {BENCH['camera_yaw_rad']}</pose>
          <always_on>true</always_on><update_rate>{BENCH['camera_rate_hz']}</update_rate>
          <camera><horizontal_fov>{BENCH['camera_hfov_rad']}</horizontal_fov>
            <image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>
            <clip><near>0.02</near><far>2</far></clip></camera>
          <plugin name="rgb" filename="libgazebo_ros_camera.so">
            <ros><namespace>/camera</namespace></ros>
            <frame_name>camera_d435i_optical_frame</frame_name>
          </plugin>
        </sensor>
      </link></model>
    </world></sdf>""")
    if not compressed:
        # Configure the Humble image_transport plugin before the first advertisement.
        ros = root.find(".//plugin[@name='rgb']/ros")
        ET.SubElement(ros, 'parameter', name='.color.image_raw.format', type='string').text = 'png'
    link = root.find('world/model/link')
    if closeup:
        sx, sy, sz = OFFSETS['slot_a_origin']
        root.find('world/gui/camera/pose').text = vec((sx+0.066, sy-0.124, table+0.140, 0, 0.76, 2.06))
    mesh = directory / 'vacuum.stl'
    if suction:
        save_tray(mesh)
    shape(link, 'table', (0.06, 0.05, table/2), (0.60, 0.80, table), '0.34 0.43 0.48')
    conveyor(root, link)
    add_overhead(link)
    if belt_camera:
        add_belt_camera(link)
    for slot, color in [('slot_a_origin', '0.04 0.42 0.78'), ('slot_b_origin', '0.05 0.62 0.49')]:
        if route_fixture:
            origin = OFFSETS[slot]
            tray = ET.SubElement(root.find('world'), 'model', name='route_'+slot)
            tag(tray, 'static', 'true')
            tag(tray, 'pose', vec((*origin[:2], table+origin[2], 0, 0, 0)))
            base = ET.SubElement(tray, 'link', name='plate')
            floor = T['floor_m']
            shape(base, 'base', (0, 0, floor/2), (T['width_m'], T['depth_m'], floor), color)
            pocket_walls(base, TrayProfile.TEAM.pockets(), floor)
            continue
        if slot == 'slot_a_origin' and trial_count:
            add_handoff(root, directory, mesh, trial_count)
            continue
        sx, sy, sz = OFFSETS[slot]
        if suction:
            shape(link, slot, (sx, sy, table+sz), mesh.as_uri(), color, False)
            floor = T['floor_m']
            shape(link, slot+'_base', (sx, sy, table+sz+floor/2-0.0001),
                  (T['width_m']-0.004, T['depth_m']-0.004, floor-0.0002), color)
            shape(link, slot+'_pad', (sx, sy, table+sz+T['height_m']/2),
                  (T['pad_diameter_m']/2-0.0001, T['height_m']-0.0001), color)
            if loaded and slot == 'slot_b_origin':
                for i, (dx, dy) in enumerate(TrayProfile.SUCTION.pockets()):
                    z = table+sz+floor+BENCH['bearings']['608ZZ'][2]/2
                    add_bearing(root, '608ZZ', directory, f'load_{i}', (sx+dx, sy+dy, z))
        else:
            shape(link, slot, (sx, sy, table+sz+0.009), (T['width_m'], T['depth_m'], 0.018), color)
            for i, (dx, dy) in enumerate(TrayProfile.TEAM.pockets()):
                shape(link, slot+str(i), (sx+dx, sy+dy, table+sz+0.018),
                      (T['pocket_diameter_m']/2, 0.001), '0.03 0.04 0.06', False)
    nx, ny, nz = OFFSETS['ng_zone']
    shape(link, 'ng', (nx, ny, table+nz+NG_PLATE_HEIGHT_M/2),
          (0.085, 0.08, NG_PLATE_HEIGHT_M), '0.8 0.16 0.09')
    if route_fixture:
        # Only the isolated motion test needs the fixed stop. During a feed it
        # would overlap the moving tread, adding a second contact surface.
        if not route_feed:
            x, y, z = OFFSETS['conveyor_pick_zone']
            shape(link, 'route_stop', (x, y, table+z-0.002), (0.045, 0.045, 0.004), '0.05 0.05 0.05')
        ET.SubElement(root.find('world'), 'plugin', name='model_attachment_plugin',
                      filename='libgazebo_model_attachment_plugin_lib.so')
    else:
        add_bearing(root, part, directory)
    return ET.tostring(root, encoding='unicode')


def _arm():
    """Preserve the original joint names, masses and limits for both descriptions."""
    root = model()
    for item in root.findall('transmission'):
        root.remove(item)
    for link in root.findall('link'):
        name = link.get('name')
        for item in list(link):
            if item.tag == 'collision':
                link.remove(item)
        if link.find('inertial') is None or name == 'gripper_frame_link':
            continue
        joint = next((j for j in root.findall('joint') if j.find('parent').get('link') == name), None)
        axis = joint.find('origin') if joint is not None else link.find('inertial/origin')
        x, y, z = map(float, axis.get('xyz').split())
        if name == "base_link":  # Keep the proxy entirely above the worktop.
            x = y = 0.0
        width = 0.018 if 'jaw' in name or 'gripper' in name else 0.032
        for mesh in link.findall('visual/geometry/mesh'):
            mesh.set('filename', (SHARE / 'models/so101' / mesh.get('filename')).as_uri())
        # The wrist proxy ends above the jaws. Contact at the jaw tips uses a fixed joint.
        if name == 'gripper_link':
            x, y, z = x*0.6, y*0.6, z*0.6
        for kind in ('collision',):
            obj = ET.SubElement(link, kind)
            ET.SubElement(obj, 'origin', xyz=vec((x/2, y/2, z/2)),
                          rpy=vec((0, atan2(hypot(x, y), z), atan2(y, x))))
            ET.SubElement(ET.SubElement(obj, 'geometry'), 'box',
                          size=vec((width, width, max(width, hypot(x, y, z)))))
        gz = ET.SubElement(root, 'gazebo', reference=name)
        tag(gz, 'gravity', 'false')

    # Classic's attachment plugin coincides the two link origins.
    tcp = ET.SubElement(root, 'link', name='trial_tcp')
    inertial = ET.SubElement(tcp, 'inertial')
    ET.SubElement(inertial, 'mass', value='0.001')
    ET.SubElement(inertial, 'inertia', ixx='1e-7', iyy='1e-7', izz='1e-7', ixy='0', ixz='0', iyz='0')
    mount = ET.SubElement(root, 'joint', name='trial_tool_mount', type='fixed')
    ET.SubElement(mount, 'parent', link='gripper_link')
    ET.SubElement(mount, 'child', link='trial_tcp')
    ET.SubElement(mount, 'origin', xyz=vec(BENCH['handoff']['tcp_m']))
    tag(ET.SubElement(root, 'gazebo', reference='trial_tool_mount'), 'preserveFixedJoint', 'true')
    tag(ET.SubElement(root, 'gazebo', reference='trial_tcp'), 'gravity', 'false')
    return root


def _fixed(root, name, parent, child, xyz, rpy):
    joint = ET.SubElement(root, 'joint', type='fixed', name=name)
    ET.SubElement(joint, 'parent', link=parent)
    ET.SubElement(joint, 'child', link=child)
    ET.SubElement(joint, 'origin', xyz=vec(xyz), rpy=vec(rpy))


def robot(*, gazebo=False, publish_table_tf=False, belt_camera=False):
    """Gazebo anchors to the floor. ROS publishes table-relative TF-06 and TF-07."""
    root = _arm()
    yaw = (0, 0, BENCH['base_yaw_rad'])
    if gazebo:
        # Keep the original model-local attachment names, including trial_tcp.
        ET.SubElement(root, 'link', name='world')
        x, y, z = OFFSETS['so101_base']
        _fixed(root, 'table_mount', 'world', 'base_link', (x, y, z + OFFSETS['table_height_abs']), yaw)
    else:
        # ROS namespaces do not scope frame IDs. TB3 owns the unprefixed base_link.
        links = {link.get('name'): 'so101_' + link.get('name') for link in root.findall('link')}
        for link in root.findall('link'):
            link.set('name', links[link.get('name')])
        for ref in root.findall('joint/parent') + root.findall('joint/child'):
            ref.set('link', links[ref.get('link')])
        for ref in root.findall('gazebo'):
            if ref.get('reference') in links:
                ref.set('reference', links[ref.get('reference')])
        table = 'worktable_marker_frame'
        ET.SubElement(root, 'link', name=table)
        _fixed(root, 'table_mount', table, links['base_link'], OFFSETS['so101_base'], yaw)
        if publish_table_tf:
            ET.SubElement(root, 'link', name='world')
            _fixed(root, 'worktable_mount', 'world', table, (0, 0, OFFSETS['table_height_abs']), (0, 0, 0))
        for parent, child, xyz, rpy in camera_frames(table, belt_camera=belt_camera):
            ET.SubElement(root, 'link', name=child)
            _fixed(root, child+'_mount', parent, child, xyz, rpy)

    control = ET.SubElement(root, 'ros2_control', name='GazeboSystem', type='system')
    tag(ET.SubElement(control, 'hardware'), 'plugin', 'gazebo_ros2_control/GazeboSystem')
    for name in ARM:
        joint = ET.SubElement(control, 'joint', name=name)
        ET.SubElement(joint, 'command_interface', name='position')
        for interface in ('position', 'velocity'):
            state = ET.SubElement(joint, 'state_interface', name=interface)
            if interface == 'position':
                ET.SubElement(state, 'param', name='initial_value').text = str(BENCH['park_rad'][ARM.index(name)])
    plug = ET.SubElement(ET.SubElement(root, 'gazebo'), 'plugin',
                         name='gazebo_ros2_control', filename='libgazebo_ros2_control.so')
    ros = ET.SubElement(plug, 'ros')
    tag(ros, 'namespace', '/so101')
    tag(ros, 'remapping', '/joint_states:=/so101/joint_states')
    tag(plug, 'robot_param_node', '/so101/robot_state_publisher')
    tag(plug, 'parameters', SHARE / 'config/controllers.yaml')
    return ET.tostring(root, encoding='unicode')


def gazebo_arm(urdf_path):
    """Classic discards per-visual URDF colors during conversion. Restore them in SDF."""
    import subprocess
    from .settings import timeout
    data = subprocess.check_output(['gz', 'sdf', '-p', str(urdf_path)],
                                   timeout=timeout('pick_place_action'))
    root = ET.fromstring(data)
    for item in root.findall('.//visual'):
        mesh = item.findtext('geometry/mesh/uri', '')
        color = '0.065 0.076 0.095' if 'sts3215' in mesh else '0.94 0.56 0.055'
        material = ET.SubElement(item, 'material')
        tag(material, 'ambient', color+' 1')
        tag(material, 'diffuse', color+' 1')
    return ET.tostring(root, encoding='unicode')
