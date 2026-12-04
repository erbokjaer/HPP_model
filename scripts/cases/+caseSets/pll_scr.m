function cases = pll_scr()
%PLL_SCR  PLL bandwidth against grid strength (stage 7, EMT tier).
%   A 20 deg phase jump of the grid source at 40 s (p.grid.pjump) excites
%   the asset PLLs (p.pll.asset, SRF-PLL without prefilter) and the
%   frequency measurement; the same jump at every bandwidth (2, 5, 10,
%   20 Hz) and grid strength (SCR 10, 3, 1.5). Shows where the PLL loop
%   loses damping: in a weak grid the injected current couples back into
%   the terminal angle. The asset PLL exists in the EMT tier only (the RMS
%   assets inject along the terminal voltage, IEC 61400-27-1 / WECC), so
%   the set runs on HPP_EMT.slx; 60 s EMT runs are slow: use an event
%   window (runSweep(..., Window=[1 5])). All cases 60 s.

    cases = caseGrid("pll.asset.fBW", [2 5 10 20], "grid.SCR", [10 3 1.5]);
    cases.("grid.pjump.dphi")(:) = 20 * pi / 180;
    cases.("sim.Tstop")(:) = 60;
    cases.Properties.UserData.tier = "emt";          % the set's tier (caseTier)
end
