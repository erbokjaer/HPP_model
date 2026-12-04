function cases = cmp_phasor_emt()
%CMP_PHASOR_EMT  RMS against EMT: the Simscape phasor network with the RMS
%   assets (current injection along V) against the Simscape EMT network
%   with the converter control and the average-value VSC (HPP_EMT.slx).
%   The events of cmp_nodal_phasor (at 5 s), in 7 s runs (EMT at p.net.emtTs).
%   Run it with runCompare("cmp_phasor_emt"); differences are findings
%   about the RMS model, not regressions.

    cases = caseSets.cmp_nodal_phasor();
    cases.("sim.Tstop")(:) = 7;
    cases.Properties.UserData.tier = "emt";
    cases.Properties.UserData.compare = ["phasor", "emt"];   % runCompare
end
