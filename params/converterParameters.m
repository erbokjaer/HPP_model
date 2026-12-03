function conv = converterParameters()
%CONVERTERPARAMETERS  Grid-side converter of the assets (design.md 14.10).
%
%   The asset's converter control (converterControl: PLL, current loop,
%   modulation) drives the converter model in the network: in the Simscape
%   EMT network the Average-Value Voltage Source Converter (Three-Phase) of
%   Simscape Electrical with an LCL filter and a stiff DC link (buildTop,
%   vscChoice), driven by the PI current loop; in the Simscape phasor
%   network a current source injecting the current reference i* through a
%   first-order lag aC / (s + aC) (the closed current loop) with Cf and L2;
%   in the nodal network a current injection
%   I = (ip - j iq) e^(j th_pll). The network measures the filter voltage v and the
%   converter current i (nodal: the terminal voltage and the injected
%   current) for the converter control.
%
%   LCL filter and current loop, per unit on the asset rating (voltage on
%   the terminal voltage, reactances at f0), in the frame at w0 = 2 pi f0:
%     (L1/w0) di1/dt = vc - vn - R1 i1 - j L1 i1
%     (Cf/w0) dvC/dt = i1 - i2 - j Cf vC,    vn = vC + Rd (i1 - i2)
%     (L2/w0) di2/dt = vn - vg - R2 i2 - j L2 i2
%   The network sees the grid-side current i2. Current loop: reference
%   i1* = (ip - j iq) e^(j th_pll) + j Cf vn (grid current + capacitor
%   current), limited to |i1*| <= Imax keeping its angle; PI (kp = aC L1/w0,
%   ki = aC R1, aC = 2 pi fBW: internal model control, loop aC / s) with
%   decoupling j L1 i1 and feed-forward of vn; |vc| <= VdcNet (no
%   integration while limited). Derived values: deriveParameters.

    % LCL filter [pu on the asset rating]; resonance f0 sqrt((L1 + L2) / (L1 L2 Cf))
    conv.L1 = 0.10;          % converter-side inductance (reactance at f0)
    conv.R1 = 0.003;         % its resistance
    conv.Cf = 0.05;          % filter capacitance (susceptance at f0: 5 % reactive power)
    conv.L2 = 0.03;          % grid-side inductance (the unit transformer is in the network)
    conv.R2 = 0.002;         % its resistance
    conv.Rd = NaN;           % passive damping in series with Cf; NaN: 1 / (3 (fres/f0) Cf)

    % inner current loop
    conv.fBW   = 500;        % [Hz] bandwidth aC / 2 pi
    conv.Imax  = 1.2;        % [pu] converter current limit (magnitude of i1*, angle kept)

    % DC link: a stiff source
    conv.VdcNet = 1.25;      % [pu] DC voltage (1 pu: m = 1 gives the rated line voltage)

    % measurement for the asset controller: the network's v, i (at the
    % converter-control rate) through a first-order filter before sampling
    % at p.sim.Ts (anti-aliasing; no filter when both rates are equal)
    conv.Tmeas = 1e-3;       % [s] time constant
end
