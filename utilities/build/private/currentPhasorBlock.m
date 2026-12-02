function currentPhasorBlock(b)
    % I_re + j I_im = (ip - j iq) e^(j th_pll) for the vectors of all assets
    % of a plant (asset pu): I_re = ip cos + iq sin, I_im = ip sin - iq cos
    % (productSums: inputs to labels, aligned product rows, no crossings)
    add_block("built-in/Subsystem", b, "Position", [0 0 120 130]);
    o = struct("name", {"I_re", "I_im"}, "sum", {"I_re sum", "I_im sum"}, "signs", {"|++", "|+-"}, ...
        "t1", {["ip", "c"], ["ip", "s"]}, "t2", {["iq", "s"], ["iq", "c"]});
    productSums(b, ["ip", "iq", "th_pll"], o, Angle="th_pll", ...
        Colors=struct("ref", ["ip", "iq"], "meas", ["c", "s"]));
    set_param(b, "BackgroundColor", areaColor("interface"), "Description", ...
        "Current phasor of each asset: I = (ip - j iq) e^(j th_pll) [asset pu], for the network.");
end
