local user = 0          -- used coordinate system, set it in WEB UI
local tool   = 3        -- tool index used by every MoveJ
local vel    = 50       -- programmed speed [%]
local acc    = 50       -- acceleration [%]
local ovl    = 50       -- velocity override [%]
local blendT = 200.0    -- joint blend time [ms]; -1 = blocking
local e1, e2, e3, e4 = 0, 0, 0, 0   -- external-axis positions
local offset_flag = 0

-- initialization
SetToolDO(1, 0, 0, 1)


PTP(InfeedVacTest, ovl, -1, offset_flag, 0, 0, 0, 0, 0, 0)

PTP(TemplatePickPoint, ovl, -1, 1, 0, 30, 0, 0, 0, 0)

PTP(TemplatePickPoint, ovl, -1, offset_flag, 0, 0, 0, 0, 0, 0)

local partPresent = GetToolDI(1, 1)

while partPresent == 0 do
    SetToolDO(0, 1, 0, 1)
    partPresent = GetToolDI(1,1)
    WaitMs(10)
end

if partPresent == 1 then
    PTP(TemplatePickPoint, ovl, -1, 1, 0, 2, 10, 0, 0, 0)
    PTP(TemplatePickPoint, ovl, -1, 1, 0, 30, 10, 0, 0, 0)
    PTP(InfeedVacTest, ovl, -1, offset_flag, 0, 0, 0, 0, 0, 0)

    SetToolDO(0, 0, 0, 1)
    SetToolDO(1, 1, 0, 1)
    WaitMs(1000)
    SetToolDO(1, 0, 0, 1)
else
    SetToolDO(0, 0, 0, 1)
end