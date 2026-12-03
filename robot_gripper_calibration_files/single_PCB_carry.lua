
local user = 0          -- used coordinate system, set it in WEB UI
local tool   = 2        -- tool index used by every MoveJ
local vel    = 100       -- programmed speed [%]
local acc    = 100     -- acceleration [%]
local ovl    = 150      -- velocity override [%]
local blendT = 200.0    -- joint blend time [ms]; -1 = blocking
local e1, e2, e3, e4 = 0, 0, 0, 0   -- external-axis positions
local offset_flag = 0

-- functions
function vacuum_toggle()
    SetToolDO(0, 1, 0, 1)
    WaitMs(300)
    SetToolDO(0, 0, 0, 1)
end


z_pick = -11.34 -- calculated -11.34 from cablex_test_calib
z_out = 50
x_out = 50

PTP(Cablex_test_calib, ovl, blendT, offset_flag, 0, 0, 0, 0, 0, 0) -- Move to calibration point
Lin(Cablex_test_calib, ovl, -1, 0, 1, 1, 0, z_pick, 0, 0, 0)

vacuum_toggle()
WaitMs(2000)

Lin(Cablex_test_calib, ovl, -1, 0, 1, 1, 0, z_out, 0, 0, 0)
Lin(Cablex_test_calib, ovl, -1, 0, 1, x_out, 0, z_out, 0, 0, 0)

PTP(Cablex_test_A, ovl, blendT, offset_flag, 0, 0, 0, 0, 0, 0)
PTP(Cablex_test_R, ovl, blendT, offset_flag, 0, 0, 0, 0, 0, 0)

PTP(Cablex_test_P1, ovl, -1, offset_flag, 0, 0, 0, 0, 0, 0)

vacuum_toggle()
WaitMs(2000)

PTP(Cablex_test_H, ovl, blendT, offset_flag, 0, 0, 0, 0, 0, 0)


