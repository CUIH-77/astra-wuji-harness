from sim import *
from model import MODEL,EFFORT
BASE=ROOT/'results'/HERE.name/'batch01'
LIMIT=120
OBJECTIVES={
'hanoi':'Hanoi: transfer the red middle square ring onto the blue large ring on its post; then put the yellow small ring onto the red there. Release completely and let stabilize for at least 2 s. Post diameter 16 mm, height from table 216 mm, spacing 208 mm, deck z=36 mm; red,blue,yellow widths 66,100,50 mm respectively, all height 49.5 mm with square holes.',
'bucket':'Put the food carton inside the red bucket, then raise the bucket so all four bottom reference points rise by at least 150 mm with the food still inside. Carton about 49.5 x 126 x 78.8 mm (200g), bucket about 390 x 260 x 180 mm with a hinged thin handle, bucket body about 1.63 kg.',
'hammer':'Use the hammer to drive the nail into the wooden board by 40 mm. Hold the achieved state for 0.5 seconds. Board top z=110 mm, nail head diameter 36.4 mm, hammer square handle width 50.8 mm length 254 mm, tool about 295 g. The simulator advances the nail on downward head impacts.'}
PERM={1:'Only right arm/hand actions are allowed. Left stays fixed; do not use it to support or touch task objects.',
2:'You can operate the left and right arms and hands to work together on the task.'}
PERM[3]=PERM[2]+' Both wrist views can provide complementary information missing from the main or opposite view. Each side can move to observe and can execute manipulation; freely allocate and exchange roles, including simultaneous actions.'
def prompt(task,phase):
    return f"""You are Astra controlling a simulated dual YAM + Wuji 2.2 robot. Complete the task in at most 120 decisions. {OBJECTIVES[task]} {PERM[phase]}
Each turn gives three synchronized RGBs in order main, left_wrist, right_wrist. Only supplied public data allowed. No tools, shell or files. Table z=0. Camera origin p in m and rotation R columns right/up/back in world; projection ray R @ [u-239.5,179.5-v,-f]. You may use calibrated RGB geometry and known dimensions. Robot p is world position of hand mount (not fingertips); r is absolute world-from-mount rotation vector radians. q first six arm then 20 finger angles. At reset joint axes and anchors are in mount coordinates. Finger order thumb,index,middle,ring,little (4 per finger). tip_N are external distal forces, not object-specific.
Return only ONE JSON object, no markdown. Keys: seconds (0.5 to 3 in .05 increments), purpose (one of observe, approach, grasp, manipulate, release, recover, wait), and optional left and/or right. Each side is an object with one or more keys p=[x,y,z] absolute meters, r=[rx,ry,rz] absolute rotation vector radians, h=[20 absolute finger servo angles radians within limits]. Omitted fields hold the LAST command, not measured position. With no side it waits. Both commanded sides move concurrently. Joint-space smooth interpolation. No multi-step plans in the output.
A rejected step costs one decision but does not move anything. Use feedback, inspect new images and adapt; preserve progress. Robot self-collisions over 0.01 mm along planned interpolation are rejected. Task objects interact physically. There is no automatic correction or grasp. Keep trying alternative viable approaches after failures. The simulator ends on success; only if you judge the task unrecoverable may you explicitly give up with {{"stop":true}}. No invented observations. Use efficient actions and terse numeric output."""
def jobs():
    batch=json.loads((BASE/'batch.json').read_text())
    for k in range(3):
        for i in range(3):
            for t in TASKS:
                p=(k+i)%3+1
                yield f'{t}_{i+1}_P{p}',t,p,batch['seeds'][t][i]
def config():
    import secrets
    BASE.mkdir(parents=True)
    seeds={t:[secrets.randbits(63) for _ in range(3)] for t in TASKS}
    save(BASE/'batch.json',dict(seeds=seeds,model=MODEL,effort=EFFORT,limit=LIMIT,environment=provenance(),
        assets={t:digest(p) for t,p in SOURCES.items()},
        sources={str(p.relative_to(ROOT)):digest(p) for p in [*HERE.glob('*.py'),Path(H.__file__),Path(H.core.__file__),HERE.parent/'exp002_blind/blind.py']}))
    import shutil
    (BASE/'source').mkdir()
    for f in HERE.glob('*.py'):shutil.copy2(f,BASE/'source'/f.name)
if __name__=='__main__':config()
