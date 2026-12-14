"""Three isolated copies of the pinned instrumented controller/dynamics."""
import json,os
from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    positions=json.loads((Path(os.environ['D2_RUNTIME'])/'initial_positions.json').read_text())['positions'];nodes=[]
    for i,p in enumerate(positions):
        d=f'drone_{i}'
        nodes.extend([
            Node(package='so3_quadrotor_simulator',executable='quadrotor_simulator_so3',namespace=d,name='plant',output='screen',parameters=[{'is_tracker':True,'rate.odom':50.,'rate.simulation':1000.,'quadrotor_name':d+'/base_link',**{'simulator.init_state_'+axis:float(x) for axis,x in zip('xyz',p)}}],remappings=[('cmd','so3_cmd'),('imu','sim/imu'),('/respawn','/'+d+'/respawn')]),
            Node(package='so3_control',executable='network_control_node',namespace=d,name='controller',output='screen',parameters=[{'is_simulation':True,'use_disturbance_observer':True,'disturbance_observer_type':'HGDO','hover_thrust':.375,'record_log':False}],remappings=[('imu','sim/imu'),('position_cmd','so3_control/pos_cmd'),('/respawn','/'+d+'/respawn')]+[('/mavros/'+suffix,'/d2_simulation_only/'+d+'/unconnected_mavros/'+suffix) for suffix in ['state','setpoint_raw/attitude','set_mode','cmd/arming']]),
            Node(package='tf2_ros',executable='static_transform_publisher',name=d+'_camera_tf',arguments=['--x','.16','--y','0','--z','0','--roll','-1.5707963267948966','--pitch','0','--yaw','-1.5707963267948966','--frame-id',d+'/base_link','--child-frame-id',d+'/camera_optical'])
        ])
    nodes.append(Node(package='tf2_ros',executable='static_transform_publisher',name='map_world_identity',arguments=['--x','0','--y','0','--z','0','--frame-id','world','--child-frame-id','map']))
    return LaunchDescription(nodes)
