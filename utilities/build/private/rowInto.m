function rowInto(sys, dst, blocks, lineName, gap)
    % Place blocks (left to right) on one line ending at input port dst
    % ("Block/k"), all centred on the port's height, and connect them:
    % blocks(1) -> blocks(2) -> ... -> dst. Straight lines.
    blocks = string(blocks);
    dBlk = extractBefore(dst, "/");  k = str2double(extractAfter(dst, "/"));
    ph = get_param(sys + "/" + dBlk, "PortHandles");
    pp = get_param(ph.Inport(k), "Position");
    x = pp(1) - gap;
    for i = numel(blocks):-1:1
        b = sys + "/" + blocks(i);
        pos = get_param(b, "Position");  w = pos(3) - pos(1);
        place(b, x - w, pp(2));
        x = x - w - 30;
    end
    for i = 1:numel(blocks) - 1
        ln(sys, blocks(i) + "/1", blocks(i+1) + "/1", "");
    end
    ln(sys, blocks(end) + "/1", dst, lineName);
end
