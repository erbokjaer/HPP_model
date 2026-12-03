function cases = pll_scr()
%PLL_SCR  PLL bandwidth against grid strength (stage 7, RMS tier).
%   A 20 deg phase jump of the grid source at 40 s (p.grid.pjump) excites
%   the asset PLLs (p.pll.asset, SRF-PLL without prefilter) and the
%   frequency measurement; the same jump at every bandwidth (2, 5, 10,
%   20 Hz) and grid strength (SCR 10, 3, 1.5). Shows where the PLL loop
%   loses damping: in a weak grid the injected current couples back into
%   the terminal angle. RMS is only approximate for fast PLLs
%   (docs/design.md, section 14.1); the EMT case set (Simscape EMT, work
%   package D) is meant to repeat this map. All cases 60 s.

    cases = caseGrid("pll.asset.fBW", [2 5 10 20], "grid.SCR", [10 3 1.5]);
    cases.("grid.pjump.dphi")(:) = 20 * pi / 180;
    cases.("sim.Tstop")(:) = 60;
end
