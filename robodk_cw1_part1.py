from robodk.robolink import *
from robodk.robomath import *
import time

RDK = Robolink()

# NAMES
ROBOT_NAME = 'ABB IRB 4600-20/2.50'
HOME_NAME  = 'home_ref'
HOLD_RHYTHM = False

CFG = {
 'peanut': dict(
    pick='peanut_pick1_robot', pick_app='peanut_pick1_app_robot',   # on conveyor
    drop='peanut_drop', drop_app='peanut_app_drop',               # on pallet 
    conv='peanut Conveyor Belt Wide (2m)',
    conv_start='start_peanut_conveyor', conv_pick1='peanut_pick1',  # belt positions
    replace_prog='replace_peanut_boxes',                                  # your reset program name
    box_name='box',                                                 # name of peanut boxes
    box_h=105, cols=3, rows=3, pitch_x=400, pitch_y=300,            # pallet pitches (mm)
    dir_x=1, dir_y=1, conv_pitch=400, layers=1),
 'cashew': dict(
    pick='cashew_pick1_robot', pick_app='cashew_pick1_app',
    drop='cashew_box_drop_1', drop_app='cashew_box_dropapp_1',
    conv='cashew Conveyor Belt Wide (2m)',
    conv_start='start_cashew_conveyor', conv_pick1='cashew_pick1',
    replace_prog='replace_cashew_boxes',
    box_name='cashew_box',
    box_h=400, cols=3, rows=3, pitch_x=400, pitch_y=400,
    dir_x=1, dir_y=1, conv_pitch=500, layers=1),
}

SEQUENCE    = ['peanut', 'cashew', 'peanut']   # 2 peanut + 1 cashew per minute
SLOT        = 20.0                             # seconds per pick
MAX_MINUTES = None                               # None = run until a pallet is full
DETECT_T, GRIP_T = 0.5, 0.3                    # s
SPEED_L, SPEED_J = 1000, 120                   # mm/s, deg/s
# ==========================================================================




def get(name, typ):
    it = RDK.Item(name, typ)
    if not it.Valid():
        raise Exception('Item not found: ' + name)
    return it

robot = get(ROBOT_NAME, ITEM_TYPE_ROBOT)
tool  = [c for c in robot.Childs() if c.Type() == ITEM_TYPE_TOOL][0]
home  = get(HOME_NAME, ITEM_TYPE_TARGET)
robot.setPoseTool(tool)
robot.setSpeed(SPEED_L, SPEED_J)

RDK.setSimulationSpeed(1)

# reset boxes with replace programs
for name, L in CFG.items():
    prog = RDK.Item(L['replace_prog'], ITEM_TYPE_PROGRAM)
    if prog.Valid():
        prog.RunProgram()
        prog.WaitFinished()
    else:
        print('Note: replace program not found: ' + L['replace_prog'])

for name, L in CFG.items():
    L['pick_t']     = get(L['pick'], ITEM_TYPE_TARGET)
    L['pick_app_t'] = get(L['pick_app'], ITEM_TYPE_TARGET)
    L['drop_t']     = get(L['drop'], ITEM_TYPE_TARGET)
    L['dropapp_t']  = get(L['drop_app'], ITEM_TYPE_TARGET)
    L['pallet']     = L['drop_t'].Parent()
    L['conv_i']     = get(L['conv'], ITEM_TYPE_ROBOT)

    st = RDK.Item(L['conv_start'], ITEM_TYPE_TARGET)
    p1 = RDK.Item(L['conv_pick1'], ITEM_TYPE_TARGET)
    L['d_start'] = (st.Joints().list()[0] if st.Valid() else L['conv_i'].Joints().list()[0])
    L['d_pick1'] = (p1.Joints().list()[0] if p1.Valid() else L['d_start'])
    delta = L['d_pick1'] - L['d_start']
    L['dir'] = 1 if delta >= 0 else -1                      # belt direction from taught targets

    L['conv_i'].setJoints([L['d_start']])                   # belt at start, boxes away

    # approach pose relative to the drop pose (keeps taught approach distance)
    L['app_rel'] = invH(L['drop_t'].Pose()) * L['dropapp_t'].Pose()

    # boxes on this belt 
    L['boxes'] = [o for o in RDK.ItemList(ITEM_TYPE_OBJECT) if o.Name() == L['box_name']]
    L['count'] = 0
    L['per_layer'] = L['cols'] * L['rows']
    print('%s: %d boxes found on belt' % (name, len(L['boxes'])))


def drop_pose(L, n):
    layer, idx = divmod(n, L['per_layer'])
    row, col = divmod(idx, L['cols'])
    off = transl(L['dir_x'] * col * L['pitch_x'],
                 L['dir_y'] * row * L['pitch_y'],
                 layer * L['box_h'])
    place = off * L['drop_t'].Pose()                         # in pallet frame
    return place, place * L['app_rel']


def nearest_box(L):
    ref = L['pick_t'].PoseAbs().Pos()
    return min(L['boxes'], key=lambda o: norm(subs3(o.PoseAbs().Pos(), ref)))


def solve(pose, seed, L):
    # pose is relative to the pallet frame; give IK the frame and tool explicitly
    ref = invH(robot.PoseAbs()) * L['pallet'].PoseAbs()   # pallet frame w.r.t. robot base
    j = robot.SolveIK(pose, seed, tool.PoseTool(), ref)
    if j is None or len(j.list()) < 6:
        raise Exception('Pose unreachable for %s box %d' % (L['box_name'], L['count'] + 1))
    return j

def conv_move(L, d_to, speed=100.0):
    """Move the belt smoothly to joint value d_to (mm) at 'speed' mm/s."""
    c = L['conv_i']
    d_from = c.Joints().list()[0]
    dist = abs(d_to - d_from)
    if dist < 1e-3:
        return
    steps = max(1, int(dist / 10))
    for i in range(1, steps + 1):
        c.setJoints([d_from + (d_to - d_from) * i / steps])
        time.sleep(10.0 / speed)




def pick_and_place(name):
    L = CFG[name]
    t, clock = {}, [time.time()]

    def lap(label):
        now = time.time(); t[label] = now - clock[0]; clock[0] = now

    # all joint solutions are seeded from taught drop target
    robot.setPoseFrame(L['pallet'])
    place, place_app = drop_pose(L, L['count'])
    seed = L['drop_t'].Joints()
    print('pallet frame:', L['pallet'].Name(), '| type:', L['pallet'].Type())
    print('drop parent:', L['drop_t'].Parent().Name())
    print('seed joints:', seed.list())
    print('taught drop pose:', place)
    print('taught drop abs :', L['drop_t'].PoseAbs())
    j_place = solve(place, seed, L)
    j_app   = solve(place_app, seed, L)

    time.sleep(DETECT_T); lap('Box Detection')

    robot.MoveJ(L['pick_app_t'].Joints())
    robot.MoveL(L['pick_t'].Joints())

    # choose the box nearest the tool tip, and report distances
    tcp = tool.PoseAbs().Pos()
    dists = sorted((norm(subs3(o.PoseAbs().Pos(), tcp)), o) for o in L['boxes'])
    print('%s: nearest box distances (mm): %s' % (name, [round(d) for d, _ in dists[:3]]))
    box = dists[0][1]
    box.setParentStatic(tool)                             # vacuum ON
    L['boxes'].remove(box)
    time.sleep(GRIP_T); lap('Robot Pick')

    robot.MoveL(L['pick_app_t'].Joints()); lap('Lift/Retraction')

    # transfer, with the belt indexing at the same time
    robot.MoveJ(j_app, False)                             # non-blocking
    conv_move(L, L['d_pick1'] + L['dir'] * L['conv_pitch'] * (L['count'] + 1), speed=200)
    robot.WaitMove(); lap('Transfer Motion')

    robot.MoveL(j_place)
    box.setParentStatic(L['pallet'])                      # vacuum OFF
    time.sleep(GRIP_T)
    robot.MoveL(j_app); lap('Place Operation')

    robot.MoveJ(home.Joints()); lap('Return Motion')

    L['count'] += 1
    t['Total Cycle Time'] = sum(t.values())
    return t

def full(L):
    return L['count'] >= L['per_layer'] * L['layers']


# MAIN
robot.MoveJ(home)

# bring the first box of each line to its pick position
for name in ('peanut', 'cashew'):
    conv_move(CFG[name], CFG[name]['d_pick1'], speed=300)

log, minute = [], 0
while not all(full(CFG[n]) for n in CFG) and (MAX_MINUTES is None or minute < MAX_MINUTES):
    minute += 1
    for name in SEQUENCE:
        L = CFG[name]
        if full(L):
            continue                       # this pallet is done, skip its slot
        t0 = time.time()
        times = pick_and_place(name)
        log.append((name, times))
        print('%s box %d/%d: %.1f s' % (name, L['count'], L['per_layer'] * L['layers'], times['Total Cycle Time']))

        left = SLOT - (time.time() - t0)
        if HOLD_RHYTHM and left > 0:
            time.sleep(left)
        elif left <= 0:
            print('WARNING: cycle longer than %.0f s slot' % SLOT)

robot.MoveJ(home.Joints())
print('Done. Peanut: %d boxes, Cashew: %d boxes' % (CFG['peanut']['count'], CFG['cashew']['count']))

print('\nAverage cycle time breakdown (s)')
for prod in CFG:
    rows = [t for n, t in log if n == prod]
    if rows:
        print(prod)
        for k in rows[0]:
            print('  %-18s %.2f' % (k, sum(r[k] for r in rows) / len(rows)))