function grid = gridParameters()
%GRIDPARAMETERS  Point of connection and grid equivalent (typical values).

    grid.Pmax_poc = 180e6;   % [W]  export limit at point of connection
    grid.Pbase    = 180e6;   % [W]  power base (= system MVA base of the network
                             %      model and the HPPC per-unit interface)
    grid.Pref     = 150e6;   % [W]  plant power reference (from TSO/market)
    grid.f0       = 50;      % [Hz] nominal frequency

    % Step in the TSO power reference (Pref + dP from t0); dP 0 = no step.
    % Case set hppc_p.
    grid.Pstep.t0 = 40;      % [s]  time of the step
    grid.Pstep.dP = 0;       % [W]  change of Pref

    % TSO reactive power reference (+ = export) with an optional step.
    % Case set hppc_qv.
    grid.Qref     = 0;       % [var]
    grid.Qstep.t0 = 40;      % [s]
    grid.Qstep.dQ = 0;       % [var] change of Qref

    % Grid Thevenin equivalent at the POC
    grid.Vpoc = 132e3;       % [V]  nominal POC voltage
    grid.SCR  = 10;          % [-]  short-circuit ratio, Ssc / Pmax_poc
    grid.XR   = 10;          % [-]  X/R ratio of the grid impedance
    grid.E    = 1.0;         % [pu] Thevenin source voltage (angle 0)

    % Grid voltage dip (source voltage of the Thevenin equivalent); depth 0
    % = no dip. Used for fault-ride-through tests (case set wt_frt).
    grid.dip.t0    = 30;     % [s]  start
    grid.dip.dur   = 0.15;   % [s]  duration
    grid.dip.depth = 0;      % [pu] reduction of E during the dip

    % Grid frequency step (pu on f0); df 0 = no event. Seen by the plant
    % controllers (network bus) and the HPPC (TSO bus). Case set freq_step.
    grid.fev.t0 = 40;        % [s]  time of the step
    grid.fev.df = 0;         % [pu] frequency change (0.004 = +0.2 Hz)

    % Phase jump of the grid source (stage 7: excites the PLLs), e.g. a line
    % trip that changes the angle across the grid impedance; dphi 0 = none
    grid.pjump.t0   = 40;    % [s]
    grid.pjump.dphi = 0;     % [rad] (+ = grid angle ahead; 20 deg = 0.349)

    % Imposed frequency profile (sys.swing = 0): piecewise linear deviation
    % from f0, pu, added to the step above. 10 points (fixed size); unused
    % points at large times. For the Energinet test profiles.
    grid.fprof.t  = (0:9) * 1e4;   % [s]  increasing
    grid.fprof.df = zeros(1, 10);  % [pu]

    % System frequency model (sys.swing = 1): the grid source is an
    % aggregated system behind the grid impedance, whose frequency follows a
    % swing equation, in pu on Ssys:
    %   2H dw/dt = Pm + dP_hpp - dP_dist - D w
    %   governor + turbine: xg' = (-w/R - xg)/Tg,  Pm' = (xg - Pm)/Tt
    % dP_hpp: change of P_poc since tStartupEnd (the system is balanced at tStartupEnd).
    % The grid angle theta = integral of 2 pi f0 w rotates the source in
    % both modes. Nordic-like per-unit values on a 10 GW system: the HPP
    % (180 MW) is a small participant (~2 %), so its own (not yet
    % validated) behaviour does not dominate the system dynamics; the
    % frequency trajectory in pu does not depend on Ssys (checked 2 vs 40
    % GVA, 2026-12-01); dist.dP 3.5 % ~ the Nordic dimensioning incident
    % (1.4 GW of 40 GW). Set a smaller Ssys for an HPP-dominated system.
    grid.sys.swing = 0;      % 0: imposed frequency (fev, fprof), 1: swing equation
    grid.sys.Ssys  = 10e9;   % [VA] system rating
    grid.sys.H     = 4;      % [s]  inertia constant on Ssys
    grid.sys.D     = 1;      % [pu P / pu f] load damping
    grid.sys.R     = 0.2;    % [pu f / pu P] governor droop (FCR)
    grid.sys.Tg    = 0.5;    % [s]  governor time constant
    grid.sys.Tt    = 5;      % [s]  turbine / FCR activation time constant
    % End of start-up: until here the grid frequency is held at 50 Hz while
    % the HPP ramps up; here the balance is frozen and the frequency
    % dynamics start (swing equation, or the grid machine's governor). Too
    % early (HPP not settled): slow frequency drift afterwards. Events must
    % come after it (one before it is partly cancelled). runCase warns
    % (runCase:startupEndEarly) when either happens.
    grid.sys.tStartupEnd = 39;   % [s]  the HPP ramps up until ~38 s
    grid.sys.dist.t0 = 40;   % [s]  disturbance (loss of generation)
    grid.sys.dist.dP = 0;    % [pu of Ssys] + = loss of generation / load increase

    % Grid source of the Simscape network (compile-time, compileSignature):
    %   1 (ideal)   E behind Zg; frequency and angle from the Grid frequency
    %             block (imposed or swing equation, above); dips reduce E
    %   2 (machine) an aggregated synchronous machine (round rotor, Ssys, H)
    %             from Simscape library blocks: ST1C exciter, IEEE G1
    %             governor and turbine (K = 1/sys.R, servo sys.Tg, turbine
    %             sys.Tt), Machine Mechanical Power (H, load damping sys.D);
    %             a Dynamic Load at its bus and a pi line to the POC; the
    %             grid frequency is its speed. The dip is a three-phase
    %             fault (Fault blocks, dip.t0, dip.dur, cleared at current
    %             zero in EMT) at the POC through Zf = Zsc (1 - depth) /
    %             depth: the POC voltage drops to about 1 - depth without a
    %             phase jump; sys.dist.dP steps its mechanical power down at
    %             dist.t0. Start-up logic (orange "start-up" blocks): until
    %             sys.tStartupEnd the shaft power follows the machine's electrical
    %             torque, so the HPP's ramp-up does not move the frequency;
    %             at tStartupEnd the difference is frozen and added to the
    %             governor's output (G1 is linear: the same as a turbine
    %             started at the balanced power), so the governor takes over
    %             from a balanced system at 50 Hz with any tStartupEnd after the HPP
    %             has settled, as with the ideal source. Exciter and governor measurements
    %             are held at V0, Efd0, P0 until sm.tMeasHold. Events must come
    %             after tStartupEnd. fev, fprof and pjump do not apply.
    % The nodal network always uses the ideal source.
    grid.source = 1;         % 1 ideal, 2 synchronous machine (a number, so case sets can set it)
    grid.sm.Pload = 0.5;     % [pu of Ssys] system load at the machine bus (the machine's initial output)
    grid.sm.Qload = 0;       % [pu of Ssys] its reactive power
    % The system load is a Dynamic Load (Three-Phase): constant P, Q down to
    % loadVmin, constant impedance below (a lower limit turns it into a near
    % short in a fault: Vmin^2 / P). load step: P, Q change by dP, dQ at t0
    % (tunable).
    grid.sm.loadVmin = 0.8;  % [pu] constant-impedance limit (compile-time)
    grid.sm.step.t0 = 40;    % [s]  load step
    grid.sm.step.dP = 0;     % [pu of Ssys] + = more load
    grid.sm.step.dQ = 0;     % [pu of Ssys]
    % The line from the machine bus to the POC is a pi section (series R-L
    % = Zsc - jXs, so the SCR at the POC is kept; C/2 to ground at each
    % end). Its length follows from its reactance per km.
    grid.sm.xkm = 0.4;       % [ohm/km] overhead line reactance
    grid.sm.ckm = 9e-9;      % [F/km]   overhead line capacitance to ground
    grid.sm.V0    = 1.0;     % [pu] terminal voltage, initial and exciter reference
    grid.sm.tMeasHold = 0.005;   % [s] start-up hold of the measured V_T, Ifd, Te (they read 0 at t = 0)
    % machine data (standard parameters, pu on Ssys; block defaults, Kundur)
    grid.sm.Ra    = 0.003;   grid.sm.Xl    = 0.15;
    grid.sm.Xd    = 1.81;    grid.sm.Xq    = 1.76;
    grid.sm.Xdd   = 0.3;     grid.sm.Xqd   = 0.65;    % transient
    grid.sm.Xddd  = 0.23;    grid.sm.Xqdd  = 0.25;    % subtransient
    grid.sm.Td0d  = 8;       grid.sm.Tq0d  = 1;       % [s] open-circuit time constants
    grid.sm.Td0dd = 0.03;    grid.sm.Tq0dd = 0.07;
end
