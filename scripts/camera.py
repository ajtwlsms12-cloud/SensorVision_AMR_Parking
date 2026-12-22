import math,sys,subprocess
view=int(sys.argv[1])
x,y,z,pitch,yaw={
    0:(0,-37,103,1.27,math.pi/2),
    1:(-37.2,-36,1.6,.11,0),
    2:(-27.45,-37.6,1.83,.33,-2.045),
    3:(-29.7,-40.96,.068,-.15,-math.pi/2),
    4:(-28.25,-40.25,.28,.015,-2.38),
    5:(-38,-56,2.25,.13,math.pi/2),
    6:(38,-56,2.25,.13,math.pi/2)
}[view]
a,b=math.cos(yaw/2),math.sin(yaw/2)
c,d=math.cos(pitch/2),math.sin(pitch/2)
req=f'pose: {{position: {{x:{x},y:{y},z:{z}}},orientation: {{x:{-b*d},y:{a*d},z:{b*c},w:{a*c}}}}}'
subprocess.run(['gz','service','-s','/gui/move_to/pose','--reqtype','gz.msgs.GUICamera',
                '--reptype','gz.msgs.Boolean','--timeout','3000','--req',req],check=True)
