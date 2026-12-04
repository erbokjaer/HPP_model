function cases = cmp_nodal_phasor()
%CMP_NODAL_PHASOR  The two RMS networks compared: nodal solver against the
%   Simscape phasor network (HPP_RMS.slx, ideal grid source). Events at
%   5 s (the plant starts from zero output and its Q loops settle first) in
%   10 s runs:
%   - a 150 ms voltage dip of 0.5 pu (fault ride-through);
%   - a +0.5 Hz frequency step (LFSM-O);
%   - a 20 deg phase jump of the grid source;
%   - a +30 Mvar Q_ref step at the POC (Q control).
%   Run it with runCompare("cmp_nodal_phasor"): every case on each model in
%   UserData.compare, saved to results/cmp_nodal_phasor_<model>/, then
%   plotCompare overlays the models. cmp_phasor_emt uses the same events.
    x = 20;
    T = {"sim.Tstop", 10+x};  t0 = 5+x;
    cases = caseList({
        "dip 0.5"                  [T, {"grid.dip.t0", t0, "grid.dip.depth", 0.5}]
        "+0.5 Hz LFSM-O"           [T, {"grid.fev.t0", t0, "grid.fev.df", 0.010}]
        "phase jump 20 deg"        [T, {"grid.pjump.t0", t0, "grid.pjump.dphi", 20 * pi / 180}]
        "Q step +30 Mvar"          [T, {"grid.Qstep.t0", t0, "grid.Qstep.dQ", 30e6}]
    });
    cases.Properties.UserData.tier = "rms";
    cases.Properties.UserData.compare = ["nodal", "phasor"];   % runCompare
end
