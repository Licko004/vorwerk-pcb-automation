

SetToolDO(0, 1, 0, 1)

WaitMs(10000)

SetToolDO(0, 0, 0, 1)

-- SetToolDO(0, 1, 0, 1)   -- vacuum ON

-- -- read and print part-present (DI0) for 10 s while vacuum is on
-- local elapsed = 0
-- while elapsed < 10000 do
--     local partPresent = GetToolDI(0, 1)
--     PrintMsg("Part present (DI0):", partPresent)
--     WaitMs(100)
--     elapsed = elapsed + 100
-- end

-- SetToolDO(0, 0, 0, 1)   -- vacuum OFF