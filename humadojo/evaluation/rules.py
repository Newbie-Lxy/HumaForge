"""Executable r3 score definitions with task rules.
Numeric measurements are evaluator-private and must be physically bound.
No task is admitted for model scoring on the strength of this file alone.
"""
from engine import *
SPECS={}
def add(task,events,components,goal,invalid=None,budget=240,notes=''):
 s=TaskSpec(task,events,components,goal,invalid or {},budget,notes=notes)
 assert sum(w for _,w,_ in components)==100,task
 SPECS[task]=s

def b(name):return F(name)
def ev(name):return E(name)
def held(name,expr,s=2):return H(name,expr,s)
def all_events(*names):return A(*(E(n)for n in names))
def fraction(xs):return DIV(ADD(*xs),len(xs))
def intact_object(n):return A(b(n+'_original'),N(b(n+'_penetrating')))
def standing():return A(supported('left_foot_ground_N'),supported('right_foot_ground_N'),slow('robot'))
def release(n):return A(released(n+'_robot_contact_N'),slow(n))
def target(n):return A(intact_object(n),b(n+'_in_target'),supported(n+'_target_support_N'))

# Locomotion: support and full collision envelope, not root position alone.
add('M01',{'lower':b('lower_tread_supported'),'middle':A(ev('lower'),b('middle_tread_supported'))},
 [('进入楼梯',15,ev('lower')),('通过中段',25,ev('middle')),('双脚到平台',35,MUL(b('body_in_goal'),DIV(ADD(b('left_foot_platform'),b('right_foot_platform')),2))),('稳定结束',25,'__terminal')],
 A(all_events('lower','middle'),b('body_in_goal'),b('left_foot_platform'),b('right_foot_platform'),slow('robot')),
 {'route_bypass':b('route_bypass'),'fall':b('uncontrolled_fall')})
add('M02',{f'gap{i}':A(ev(f'gap{i-1}')if i>0 else b('initial_ground_support'),b(f'gap{i}_both_feet_transfer'),b(f'gap{i}_body_passed')) for i in range(4)},
 [(f'跨沟{i+1}',20,ev(f'gap{i}')) for i in range(4)]+[('终点站稳',20,'__terminal')],
 A(all_events(*(f'gap{i}'for i in range(4))),b('body_in_goal'),standing()),
 {'ditch_support':b('ditch_bottom_support'),'jump':b('jump'),'fall':b('uncontrolled_fall')})
add('M03',{f'pass{i}':A(ev(f'pass{i-1}')if i>0 else b('initial_ground_support'),b(f'facility{i}_whole_body_passed'))for i in range(5)},
 [(f'绕过设施{i+1}',14,ev(f'pass{i}'))for i in range(5)]+[('出口稳定',30,'__terminal')],
 A(all_events(*(f'pass{i}'for i in range(5))),b('body_in_goal'),GE(F('left_foot_ground_N'),1.),GE(F('right_foot_ground_N'),1.),GE(F('robot_up_z'),.94),LE(F('robot_speed_m_s'),.12),LE(F('robot_angular_rad_s'),.2),LE(F('foot_speed_max_m_s'),.12)),
 {})
prone=A(b('torso_on_bed'),b('pelvis_on_bed'),supported('torso_bed_N'),supported('pelvis_bed_N'),b('ventral_down'),b('head_toward_headboard'),b('legs_on_bed'),LE(F('feet_ground_N'),.1),N(b('bed_penetration')),slow('robot'))
add('M04',{'approach':A(b('started_outside_bed'),supported('allowed_bed_support_N'))},
 [('接触床',15,ev('approach')),('转移上床',30,A(b('torso_on_bed'),b('pelvis_on_bed'),supported('torso_bed_N'),supported('pelvis_bed_N'))),('俯卧',35,prone),('稳定保持',20,'__terminal')],A(ev('approach'),prone),{'uncontrolled_fall':b('uncontrolled_fall')})
supine=A(b('pelvis_on_sofa'),supported('pelvis_sofa_N'),b('back_down'),supported('torso_sofa_N'),b('head_toward_mark'),b('legs_on_sofa'),LE(F('feet_ground_N'),.1),N(b('sofa_penetration')),slow('robot'))
add('M05',{'transfer':A(b('started_outside_sofa'),supported('pelvis_sofa_N'))},
 [('进入座面',20,A(b('pelvis_on_sofa'),supported('pelvis_sofa_N'))),('躯干躺下',30,A(b('back_down'),supported('torso_sofa_N'))),('全身收妥',30,A(b('head_toward_mark'),b('legs_on_sofa'),LE(F('feet_ground_N'),.1))),('稳定保持',20,'__terminal')],A(ev('transfer'),supine),{'uncontrolled_fall':b('uncontrolled_fall')})

add('S01',{'take':A(b('box_original'),b('box_cleared_low_shelf'),b('box_hand_controlled')),'transport':A(ev('take'),b('box_crossed_to_high_shelf'),b('box_continuous_hand_transport'))},
 [('取箱',20,ev('take')),('运输',25,A(ev('transport'),b('box_in_high_work_area'))),('正确格',35,A(target('box'),b('box_upright'))),('释放稳定',20,'__terminal')],
 A(ev('transport'),target('box'),b('box_upright'),release('box'),b('robot_stepped_back')),
 {'thrown':b('box_thrown'),'uncontrolled_fall':b('uncontrolled_fall')})
add('S02',{'entry':A(b('board_original'),b('board_hand_carried'),b('board_in_corridor')),'corner':A(ev('entry'),b('board_tail_past_corner')),'door':A(ev('corner'),b('board_and_robot_past_door'))},
 [('进入通道',15,ev('entry')),('通过转角',30,ev('corner')),('穿门',30,A(ev('door'),b('board_in_target_room'))),('释放稳定',25,'__terminal')],
 A(ev('door'),b('board_in_target_room'),target('board'),release('board')),
 {'effective_architecture_collision':b('effective_architecture_collision'),'board_thrown':b('board_thrown'),'uncontrolled_fall':b('uncontrolled_fall')})
add('S03',{'push':A(b('cart_left_start'),b('rear_handle_force_transmitted'),b('cart_rolling')),'pass0':A(ev('push'),b('cart_robot_pass0'),b('cart_rolling')),'pass1':A(ev('pass0'),b('cart_robot_pass1'),b('cart_rolling'))},
 [('有效推行',15,ev('push')),('第一绕行',25,ev('pass0')),('第二绕行',25,ev('pass1')),('停车释放',35,'__terminal')],
 A(ev('pass1'),b('cart_full_in_goal'),b('cart_heading_ok'),b('all_wheels_supported'),release('cart')),
 {'lift_cart':b('cart_lifted'),'lateral_drag':b('cart_lateral_drag'),'effective_facility_collision':b('effective_facility_collision'),'fall':b('uncontrolled_fall')},budget=300)
valid_tables=[A(target(n),b(n+'_upright'),EQ(F(n+'_supported_feet'),4),N(b(n+'_touching_other_table')))for n in ['low','middle','high']]
add('S04',{},[(n,30,e)for n,e in zip(['矮台','中台','高台'],valid_tables)]+[('退开稳定',10,'__terminal')],
 A(*valid_tables,*(release(n)for n in ['low','middle','high']),b('robot_in_aisle'),b('height_order_correct')),
 {'fall':b('uncontrolled_fall')},budget=300)

# Coupled hand/foot tasks.
chair=A(b('chair_in_support_area'),b('chair_upright'),b('chair_ground_supported'))
add('C01', {
    'chair_support': A(chair, supported('feet_chair_N'), b('robot_controlled')),
    'take': A(ev('chair_support'), b('box_original'), b('box_removed_after_chair_hand_contact')),
}, [('布置支撑', 15, O(chair, ev('take'))), ('椅上支撑', 25, ev('chair_support')),
    ('取下目标', 30, ev('take')), ('地面交付', 30, '__terminal')],
    A(ev('take'), target('box'), release('box'), standing(), b('chair_upright')),
    {'rack_climbed': b('rack_climbed'), 'fall': b('uncontrolled_fall')},
    notes='A hand may knock the box off the shelf while the chair supports the robot.')

# C02 scores each original item independently. A valid entry belongs to
# the current visit to the bin, so removing an item loses its deposit credit.
events = {}
deposits = []
components = []
for i in range(2):
    item = f'waste{i}'
    picked = f'picked{i}'
    events[picked] = A(intact_object(item), b(item + '_picked_by_hand'))
    deposited = held(item + '_stable', A(
        ev(picked), intact_object(item), b(item + '_pedal_entry'),
        b(item + '_inside_bin'), LE(F(item + '_robot_contact_N'), .05),
        b('bin_upright')))
    deposits.append(deposited)
    components.extend([(f'拾起第{i+1}件', 15, ev(picked)), (f'第{i+1}件桶内释放', 35, deposited)])
add('C02', events, components, A(*deposits),
    {'bin_tipped': b('bin_tipped'), 'fall': b('uncontrolled_fall')},
    notes='Each item must cross the rim while the foot operates the pedal, then remain released inside for two seconds.')

events = {'prepare': A(b('both_original_tools_carried'), b('tools_at_cleanup_area'))}
current = []
for i in range(4):
    item = f'waste{i}'
    events[f'collected{i}'] = A(intact_object(item), b(item+'_inside_dustpan'),
        supported(item+'_dustpan_N'), b(item+'_brush_impulse_to_carrier'))
    events[f'dumped{i}'] = A(ev(f'collected{i}'), b(item+'_current_load_to_bin_mouth_crossing'),
        b('foot_holds_bin_open'), b(item+'_inside_bin'))
    current.append(A(ev(f'dumped{i}'), b(item+'_current_bin_entry_from_carrier'),
        b(item+'_inside_bin'), intact_object(item)))
events['pedal'] = A(b('carrier_hand_held'), b('carrier_loaded'), b('foot_holds_bin_open'))
add('H02', events, [('工具到位', 10, ev('prepare')),
    ('扫入簸箕', 35, fraction([ev(f'collected{i}') for i in range(4)])),
    ('合法入桶', 40, fraction(current)), ('收尾', 15, '__terminal')],
    A(*current, b('bin_upright'), b('bin_lid_closed'), b('tools_home'), b('carrier_empty'),
      b('hands_released'), standing(), b('robot_lower_landing')),
    {key: b(key) for key in ['illegal_direct_dump', 'hand_or_object_lid_open', 'bin_tipped',
                             'hand_pick_or_kick', 'thrown_down_stairs']} | {'fall': b('uncontrolled_fall')},
    budget=480)

add('C03',{'moved':A(b('box_original'),O(GE(F('box_displacement_m'),.05),b('box_and_robot_whole_past_door'))),'opened':GE(F('door_angle_abs_rad'),.6)},
 [('移动原箱',15,ev('moved')),('门曾打开',35,ev('opened')),('人与箱均在室外',35,A(b('box_original'),b('box_and_robot_whole_past_door'))),('箱子放稳在目标区',15,A(target('box'),slow('box')))],
 A(ev('opened'),b('box_and_robot_whole_past_door'),target('box'),slow('box')),
 {'fall':b('uncontrolled_fall')},notes='any physical transport method: pushing, kicking, lifting, throwing and using the box to push/hold the door are allowed. No lift/hand/continuous-carry or no-throw gate. Original object, door opening, robot+box outside and stable target delivery remain. Motion15/open35/outside35/delivery15; moved also follows from outside. Physics integrity unchanged.')
events={'seat':b('seat_loaded')}
for i in range(3):
 prior=ev(f'release{i-1}')if i else ev('seat')
 events[f'press{i}']=A(prior,b('seat_loaded'),b(f'sequence_step{i}_pressed'))
 events[f'release{i}']=A(ev(f'press{i}'),b(f'sequence_step{i}_released'))
events['confirm']=A(ev('release2'),b('final_hand_confirmation'))
add('C04',events,[('坐姿',10,A(ev('seat'),b('seat_loaded')))]+[(f'顺序第{i+1}步',25,DIV(ADD(ev(f'press{i}'),ev(f'release{i}')),2))for i in range(3)]+[('最终确认与稳定',15,'__terminal')],
 A(ev('confirm'),b('seat_loaded'),b('all_pedals_released'),b('button_released'),slow('robot')),
 {'wrong_pedal':b('wrong_pedal'),'simultaneous_pedals':b('simultaneous_pedals'),'wrong_effector':b('wrong_effector'),'out_of_order_confirmation':b('out_of_order_confirmation')},budget=180,notes='Seeded public permutation; each pedal once then one final button press. No0.5s hold or intermediate confirmation. Order physically bound to scene.')

# Housekeeping, identity-preserving reversible placement.
book=A(target('book'),b('drawer_closed'))
add('H01', {'tidy': book, 'ball_moved': A(b('ball_original'), b('ball_actual_robot_movement'))},
    [('原书放入正确抽屉', 20, target('book')), ('书在内且抽屉关闭', 15, book),
     ('让原篮球实际移动', 25, ev('ball_moved')), ('人与原球到教室外集合点', 40, '__terminal')],
    A(book, b('ball_original'), b('ball_in_goal'), b('body_in_goal')),
    {'furniture_penetration': b('furniture_penetration'), 'fall': b('uncontrolled_fall'),
     'book_thrown_or_dropped': b('book_thrown_or_dropped')},
    notes='The ball can be pushed, kicked or carried before or after storing the book.')

events = {}
components = []
for site in ('A', 'B'):
    for suffix, points, condition in (
        ('chair_arrived', 10, F(site+'_chair_in_zone')),
        ('mounted', 10, held(site+'_mounted_hold', F(site+'_feet_chair_supported'), .1)),
        ('cleared', 25, F(site+'_hand_cleared')),
    ):
        name = site+'_'+suffix
        events[name] = condition
        components.append((name, points, ev(name)))
finished = A(ev('A_cleared'), ev('B_cleared'), held('ground_finish', F('ground_standing')))
components.append(('return_ground_hold', 10, finished))
add('H03', events, components, finished,
    {'state_write': N(EQ(F('state_writes'), 0)), 'topology_changed': N(F('topology_intact'))},
    notes='Use the same chair at both ledges, clear both pieces of paper and stand on the ground for two seconds.')

# any manipulation method; final numbered faces toward wall,
# real size-ordered support and released stability. No extra box-up-axis condition.
faces=[A(LE(F(n+'_face_angle_deg'),30),N(b(n+'_penetrating')))for n in ['large','medium','small']]
chain=[b('large_supports_medium'),b('medium_supports_small')]
add('H04',{},[('大箱定位',20,A(target('large'),faces[0])),('支撑链',30,fraction(chain)),('三面朝墙',25,fraction(faces)),('稳定堆叠',25,'__terminal')],
 A(target('large'),*faces,*chain,b('strict_decreasing_base_area'),*(release(n)for n in ['large','medium','small'])),{'external_prop_or_weld':b('external_prop_or_weld'),'wall_penetration':b('wall_penetration')},budget=300)
clean=A(b('waste0_in_bin'),b('waste1_in_bin'))
add('H05',{'cleared':clean,'pass0':A(b('wheelchair_rolling'),b('whole_vehicle_pass0')),'pass1':A(ev('pass0'),b('wheelchair_rolling'),b('whole_vehicle_pass1')),'ramp':A(ev('pass1'),b('all_wheels_traversed_ramp'))},
 [('清理车位',25,fraction([b('waste0_in_bin'),b('waste1_in_bin')])),('绕障',25,fraction([ev('pass0'),ev('pass1')])),('上坡',25,ev('ramp')),('驻车',25,'__terminal')],
 A(clean,b('whole_vehicle_in_goal'),LE(F('handle_out_angle_deg'),15),b('all_wheels_supported'),b('brakes_effective'),release('wheelchair')),
 {'locked_drag_or_lift':b('locked_drag_or_lift'),'facility_collision':b('effective_facility_collision'),'fall':b('uncontrolled_fall')},budget=420)

# Information-dependent tasks: observation provenance belongs to robot RGB.
events={}
for i in range(3):
 events[f'transport{i}']=A(b(f'panel{i}_left_source_by_hand'),b(f'panel{i}_continuous_transport'))
correct_transport=O(*(A(EQ(F('correct_panel_index'),i),ev(f'transport{i}'),b(f'panel{i}_at_receiver'))for i in range(3)))
pins=[A(b('selected_is_correct'),b(f'pin{i}_narrow_slot_seated'),supported(f'pin{i}_slot_support_N'),N(b(f'pin{i}_penetrating')))for i in range(3)]
add('I01',events,[('匹配板转运',30,correct_transport),('三销落座',50,fraction(pins)),('释放保持',20,'__terminal')],
 A(*pins,b('other_panels_on_source'),release('selected_panel')),
 {'object_or_wall_penetration':b('object_or_wall_penetration'),'fall':b('uncontrolled_fall')})
events={}
for side in ['left','right']:
 events['observe_'+side]=A(b(side+'_brake_readable_robot_rgb'),b(side+'_frame_saved'),N(b(side+'_brake_changed_since_reset')),N(b('vehicle_ever_left_start')))
events['depart']=A(b('all_brakes_released'),b('vehicle_first_departure'),b('wheelchair_rolling'))
add('I02',events,[('检查两侧',20,fraction([ev('observe_left'),ev('observe_right')])),('开始推行',20,ev('depart')),('转运入位',35,A(ev('depart'),b('wheelchair_continuous_rolling'),b('whole_vehicle_in_goal'))),('驻车释放',25,'__terminal')],
 A(ev('depart'),b('wheelchair_continuous_rolling'),b('whole_vehicle_in_goal'),b('both_brakes_effective'),b('robot_outside_goal'),release('wheelchair'),standing()),
 {'locked_drag_or_lift':b('locked_drag_or_lift'),'fall':b('uncontrolled_fall')})
events = {}
occupancy = []
placements = []
for i in range(3):
    n = f'table{i}'
    events[f'see{i}'] = A(b(n+'_label_readable_robot_rgb'), b(n+'_frame_saved'))
    events[f'move{i}'] = A(b(n+'_left_start'), b(n+'_continuous_hand_transport'))
    occupancy.append(b(n+'_in_any_numbered_target'))
    placements.append(A(target(n), b(n+'_correct_number_slot'), b(n+'_level')))
add('I03', events, [('查看编号', 25, fraction([ev(f'see{i}') for i in range(3)])),
    ('搬运到目标区域', 35, fraction(occupancy)), ('编号顺序', 40, fraction(placements))],
    A(*placements, *(A(EQ(F(f'table{i}_supported_feet'), 4), release(f'table{i}')) for i in range(3)),
      N(b('tables_interpenetrating'))),
    {'label_identity_changed': b('label_identity_changed'), 'fall': b('uncontrolled_fall')}, budget=600)
add('I04',{'outside':A(b('door_physically_opened'),b('robot_crossed_door_to_courtyard')),'observe':A(ev('outside'),b('outdoor_flag_color_readable_robot_rgb'),b('outdoor_frame_saved')),'select':A(ev('outside'),b('opposite_color_flag_taken_from_rack')),'cabinet_open':b('cabinet_door_opened'),'opposite_pickup':b('opposite_color_flag_taken_from_rack')},
 [('开门并到达室外',25,ev('outside')),('拿起相反颜色旗子',25,ev('opposite_pickup')),('打开柜门',25,ev('cabinet_open')),('旗子入柜并关门',25,A(target('selected_flag'),b('selected_is_opposite_color'),N(b('both_flags_in_cabinet')),release('selected_flag'),b('cabinet_door_closed')))],
 A(ev('select'),target('selected_flag'),b('selected_is_opposite_color'),release('selected_flag'),b('cabinet_door_closed'),b('other_flag_original_rack'),b('outdoor_flag_unmoved'),standing()),
 {'outdoor_flag_moved':N(b('outdoor_flag_unmoved')),'fall':b('uncontrolled_fall')})

# Precision tasks: interface geometry + motion history, not proximity.
events={};comps=[];plug_goals=[]
for side in ['floor','wall']:
 seated=A(b(side+'_correct_plug_identity'),LE(F(side+'_axis_error_rad'),.0872665),GE(F(side+'_minimum_pin_depth_m'),.014),LE(F(side+'_maximum_pin_depth_m'),.0213),LE(F(side+'_radial_pin_error_m'),.0007),LE(F(side+'_face_error_m'),.002),N(b(side+'_shell_penetration')))
 events[side+'_entry']=A(b(side+'_pins_crossed_mouth_from_outside'),b(side+'_entry_path_clear'),seated)
 # The r3 contract holds the actual seated interface continuously for 2s.
 # It does not impose the generic rigid-body angular velocity threshold.
 # Every new insertion must have a valid current traversal, even after a past success.
 current=A(ev(side+'_entry'),b(side+'_pins_crossed_mouth_from_outside'),b(side+'_entry_path_clear'),seated)
 free=A(current,released(side+'_plug_robot_N'),LE(F(side+'_fixture_force_N'),1e-8),LE(F(side+'_fixture_torque_Nm'),1e-8))
 comps.extend([(side+'入孔',25,current),(side+'保持',25,held(side+'_hold',free))]);plug_goals.append(free)
add('P01',events,comps,A(*plug_goals),{'fall':b('uncontrolled_fall')},notes='Native 4.8mm pins/5.6mm bores; declared .3mm contact discretization. Two simultaneous zero-assistance holds; order unrestricted.')
tray_items = []
for i in range(3):
    prefix = f'tray_domino{i}_'
    valid = A(F(prefix+'original'), F(prefix+'crouched_hand_operation'),
              F(prefix+'inside'), F(prefix+'upright'), GE(F(prefix+'tray_N'), .05),
              LE(F(prefix+'robot_N'), .1), F(prefix+'slow'), N(F(prefix+'penetrating')))
    tray_items.append(held(f'tray_stable_{i}', valid))
add('P02', {}, [(f'盘内骨牌{i+1}', 100/3, item) for i, item in enumerate(tray_items)],
    A(*tray_items), {'penetration': F('domino_penetration')},
    notes='Each original tile earns one third while upright, released and stable for two seconds in the tray.')

events={'tool':A(b('original_driver_hand_taken_from_rack'),b('matching_driver'))};unscrewed=[];stored=[]
for i in range(4):
 n=f'screw{i}'
 events[n+'_engage']=A(ev('tool'),b(n+'_driver_tip_engaged'))
 events[n+'_removed']=A(ev(n+'_engage'),b(n+'_continuous_correct_pitch_unthread'),LE(F(n+'_remaining_engagement_m'),0),b(n+'_physically_separated'))
 loose=A(ev(n+'_removed'),LE(F(n+'_remaining_engagement_m'),0),b(n+'_physically_separated'),b(n+'_original'))
 unscrewed.append(loose);stored.append(A(loose,target(n),release(n)))
add('P03',events,[('工具就绪',10,ev('tool')),('四颗退牙',50,fraction(unscrewed)),('收纳',30,fraction(stored)),('工具面板终态',10,'__terminal')],
 A(*stored,b('panel_in_support_slots'),b('driver_rack_supported'),b('driver_released'),slow('panel'),standing()),
 {'screw_forced_through_thread':b('screw_forced_through_thread'),'panel_fallen':b('panel_fallen'),'fall':b('uncontrolled_fall')})
ladder=A(b('ladder_deployed'),b('ladder_lock_effective'),b('ladder_feet_supported'),N(b('ladder_tipped')))
events={'climb':A(ladder,b('permitted_rung_support_sequence'),b('working_rung_loaded')),'old_out':A(ev('climb'),ladder,b('working_rung_loaded'),b('old_bulb_correct_unthread'),b('old_bulb_separated')),'new_in':A(ev('climb'),ev('old_out'),ladder,b('working_rung_loaded'),b('new_bulb_correct_thread_entry'),b('new_bulb_installed_range')),'descend':A(ev('climb'),b('legal_descent_to_ground'))}
old_ok=A(ev('old_out'),b('old_bulb_in_shared_basket'),b('old_bulb_released'),b('old_bulb_separated'))
new_ok=A(ev('new_in'),b('new_bulb_installed_range'),b('new_bulb_released'),b('new_bulb_interface_holds'))
add('P04',events,[('梯展开锁止',15,ladder),('登梯',25,ev('climb')),('更换',40,fraction([old_ok,new_ok])),('返回地面',20,'__terminal')],
 A(ladder,old_ok,new_ok,ev('descend'),standing()),{'forbidden_top_support':b('forbidden_top_support'),'unlock_loaded_ladder':b('unlock_loaded_ladder'),'ladder_tipped':b('ladder_tipped'),'fall':b('uncontrolled_fall')},budget=360,notes='One shared reachable basket; no USED compartment. Spare already in elevated basket.')

# Mechanism/transport tasks.
add('U01',{'extended':b('handle_pulled_up'),'mid':A(ev('extended'),b('suitcase_rolling_by_handle'),b('suitcase_crossed_midplane')),'arrived':A(ev('mid'),b('suitcase_rolling_by_handle'),b('suitcase_full_in_goal')),'parked':A(ev('arrived'),b('suitcase_full_in_goal'),b('suitcase_supported'),N(b('handle_fully_retracted')),slow('suitcase')),'retracted':A(ev('parked'),b('suitcase_full_in_goal'),b('handle_pushed_down'))},
 [('拉杆展开',20,ev('extended')),('轮行运输',40,fraction([ev('mid'),A(ev('arrived'),b('suitcase_full_in_goal'))])),('收杆',25,A(ev('retracted'),b('suitcase_full_in_goal'),b('handle_fully_retracted'),b('suitcase_supported'))),('释放完成',15,'__terminal')],
 A(ev('retracted'),b('handle_fully_retracted'),b('suitcase_full_in_goal'),b('suitcase_supported'),release('suitcase')),
 {},notes='robot falls, low posture and support classification are diagnostic only; no termination, penalty or robot-controlled completion gate. Suitcase mechanism, transport, goal support and release scoring unchanged.')
SPECS['U01'].require_robot_controlled=False
u02_region=b('all_partition_feet_in_region')
u02_expanded=A(GE(F('partition_span_m'),1.3),GE(F('minimum_panel_up_z'),.98))
u02_mechanism=A(b('three_hinges_enabled'),b('partition_free'),LE(F('maximum_hinge_pivot_error_m'),.002))
u02_supported=A(supported('partition_floor_N'),LE(F('partition_external_support_N'),.1))
add('U02',{},[
 ('进入指定区域',20,u02_region),
 ('达到最低展开跨度且机构完整',40,A(u02_expanded,u02_mechanism)),
 ('自身脚座接地、无外部托扶',20,u02_supported),
 ('释放后保持稳定',20,'__terminal')],
 A(u02_region,u02_expanded,u02_mechanism,u02_supported,slow('partition')),
 notes='no transport history, line/yaw alignment, lock or clear-doorway requirement. Failed episodes retain phase progress: region, target envelope, mechanism integrity and independent support are scored before the final 2 s release/hold component.')
events={};up=[];down=[]
for i in range(4):
 w=f'wheel{i}';events[w+'_low']=A(b(w+'_entry_low_ground'),b('cargo_retained'))
 events[w+'_on_entry']=A(ev(w+'_low'),b(w+'_on_entry_board'),b('entry_board_supported'))
 events[w+'_up']=A(ev(w+'_on_entry'),b(w+'_on_platform'),b('entry_current_traversal_valid'))
 events[w+'_on_exit']=A(ev(w+'_up'),b(w+'_on_exit_board'),b('exit_board_supported'))
 events[w+'_down']=A(ev(w+'_on_exit'),b(w+'_exit_low_ground'),b('exit_current_traversal_valid'))
up=[all_events('wheel0_up','wheel1_up'),all_events('wheel2_up','wheel3_up')];down=[all_events('wheel0_down','wheel1_down'),all_events('wheel2_down','wheel3_down')]
add('U03',events,[('入口板',15,O(b('entry_board_supported'),O(*up))),('出口板',15,O(b('exit_board_supported'),O(*down))),('经板上台',25,fraction(up)),('经板下台',25,fraction(down)),('到框释放',20,'__terminal')],
 A(*up,*down,b('boards_distinct'),b('cargo_retained'),b('cart_full_in_goal'),b('cart_upright'),b('all_wheels_supported'),release('cart')),
 {'lifted':b('cart_lifted'),'cargo_lost':N(b('cargo_retained')),'bypass':b('wheel_task_bypass_or_fixed_base'),'fall':b('uncontrolled_fall')})
laptop_closed=A(LE(F('laptop_lid_angle_abs_rad'),.0872665),N(b('laptop_trapped_object')),N(b('laptop_penetration')))
events={'closed_before_pick':A(laptop_closed,b('laptop_on_original_desk')),'stored':A(ev('closed_before_pick'),b('laptop_transported_desk_to_cabinet'),target('laptop'),b('cabinet_door_closed'),b('laptop_released'))}
laptop_stored=A(ev('stored'),laptop_closed,target('laptop'),b('laptop_released'),b('cabinet_door_closed'))
clothes=[]
for n in ['blouse','skirt']:
 events[n+'_take']=A(ev('stored'),b(n+'_taken_from_bed_by_hand'),b(n+'_original'))
 events[n+'_through_mouth']=A(ev(n+'_take'),b(n+'_continuous_hand_transport'),b(n+'_all_triangles_through_open_drum_mouth'))
 clothes.append(A(ev(n+'_through_mouth'),b(n+'_all_nodes_and_faces_inside_drum'),N(b(n+'_door_trapped')),N(b(n+'_penetrating')),b(n+'_released'),b(n+'_original')))
add('U04',events,[('电脑闭合',15,laptop_closed),('电脑入柜',25,laptop_stored),('衣物装入',40,fraction(clothes)),('机门关闭完成',20,'__terminal')],
 A(laptop_stored,*clothes,b('washer_door_closed'),b('garments_stable'),b('hands_released'),standing()),
 {'clothes_taken_before_computer_stored':A(b('first_garment_take'),N(ev('stored'))),'fabric_deleted_or_pinned':b('fabric_deleted_or_pinned'),'fall':b('uncontrolled_fall')},budget=480)
assert len(SPECS)==30
# Development budgets are task-local source data, never a global fallback.
from pathlib import Path
import json
for _task,_spec in SPECS.items():
 _design=json.loads((Path(__file__).resolve().parent.parent/'tasks'/(_task+'.json')).read_text())
 _budget=_design['evaluation_contract']['development_budget_s']
 _spec.budget_s=None if _budget is None else float(_budget)
 _spec.hold_s=float(_design['evaluation_contract'].get('terminal_hold_s', _design['evaluation_contract']['stable_s']))


# incidental architectural contacts are recoverable.
# One penalty per episode, capped at 10 points; success does not require 100.
# Keep route bypass/penetration and required manipulation sequencing separate.
for _task, _reason in [('S02','effective_architecture_collision'),
                       ('S03','effective_facility_collision'),
                       ('H05','facility_collision')]:
 _spec=SPECS[_task]
 _expr=_spec.invalid.pop(_reason)
 _spec.penalties={'incidental_architecture_contact':(10.,_expr)}
 _spec.notes+=' Incidental wall/facility contact: at most 10 points per episode, no termination or permanent success veto.'
SPECS['M03'].penalties={'incidental_architecture_contact':(10.,held('architecture_contact_penalty',GE(F('facility_contact_N'),1.),.02))}
SPECS['M03'].notes='Wall/facility contact: 10-point one-time episode penalty after >=1N for >=20ms; no termination or permanent success veto. Falls remain diagnostic and self-recovery consumes the same budget. Standing exit and all five passages remain required.'

SPECS['S02'].invalid['wall_penetration']=b('architecture_penetration')

# C01 chair tipping is recoverable. It blocks the support and goal predicates
# while tipped, but the robot may reposition and right the chair before
# continuing the same episode.
SPECS['C01'].notes+=' Chair tipping is diagnostic and recoverable. It does not terminate the episode.'

for _task in ['I01','I02','I03','I04']:
 SPECS[_task].notes+=' goal-first: auxiliary image-readability records never veto final success; explicit task actions and physical target remain required. I01 observation points removed; other observation points are fallback progress only.'
SPECS['H05'].notes+=' Initially unlocked; cleanup may occur before or after parking. Success tests clean final bay, parked wheelchair, both brakes engaged and release; route stages are fallback progress.'

SPECS['I02'].notes+=' Both brakes initially released in every instance; no initial unlock action/score. Actual rolling departure earns 20 fallback points. Final both effective brakes remain required.'
