-- Read-only excerpt from /Mirobot@simulationScript in the supplied
-- "Mirobot joint space control.ttt" scene.
-- Extracted for Task I convention auditing; the .ttt file was not changed.

local joint1 = sim.getJointPosition(joint1)
local joint2 = sim.getJointPosition(joint2)
local joint3 = sim.getJointPosition(joint3)
local joint4 = sim.getJointPosition(joint4)
local joint5 = sim.getJointPosition(joint5)
local joint6 = sim.getJointPosition(joint6)

x =  GetPreciseDecimal(180*joint1/3.1415926,1)
y = -GetPreciseDecimal(180*joint2/3.1415926,1)
z = -GetPreciseDecimal(180*joint3/3.1415926,1)
a =  GetPreciseDecimal(180*joint4/3.1415926,1)
b = -GetPreciseDecimal(180*joint5/3.1415926,1)
c = 180*joint6/3.1415926

-- Older command includes Joint 6, but is commented out in the scene:
-- data_move="G90 G01 X"..x.."Y"..y.."Z"..z.."A"..a.."B"..b.."C"..c.."F2000\r\n"

-- Active command omits the C/Joint-6 field:
data_move="G90 G0 X"..x.."Y"..y.."Z"..z.."A"..a.."B"..b.."F500\r\n"
