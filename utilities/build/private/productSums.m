function productSums(b, ins, outs, opts)
%PRODUCTSUMS  Fill subsystem b with outputs of the form a1 b1 +- a2 b2.
%   productSums(b, ins, outs) with ins the inport names (in port order)
%   and outs a struct array with fields name (outport), sum (round sum
%   block name), signs ("|++" or "|+-"), t1 = [a1 b1], t2 = [a2 b2] (names
%   of inputs or of the trigonometric labels c, s). opts.Angle: the name of
%   an input that is an angle; it gives the labels c = cos, s = sin.
%   Layout: every input to a label (Goto) on the left; per output two
%   product rows (inputs from labels at their ports), the first one
%   straight into the round sum, the second up into its lower port, the
%   sum straight into the outport. No crossing lines.
arguments
    b string
    ins (1,:) string
    outs struct
    opts.Angle (1,1) string = ""
    opts.Colors = struct("ref", string.empty, "meas", string.empty)
end
col = @(t) tagColor(opts.Colors, t);
% inputs -> labels
y = 40;
for k = 1:numel(ins)
    blk = b + "/" + ins(k);
    add_block("simulink/Sources/In1", blk, "Port", num2str(k));
    setC(blk, 20, y, 30, 14);
    if ins(k) == opts.Angle
        % angle -> cos -> [c]; branch -> sin -> [s] one row below
        add_block("simulink/Math Operations/Trigonometric Function", b + "/cos", "Operator", "cos");
        add_block("simulink/Math Operations/Trigonometric Function", b + "/sin", "Operator", "sin");
        setC(b + "/cos", 110, y, 30, 24);  setC(b + "/sin", 110, y + 45, 30, 24);
        gc = addGoto(b, "c", col("c"));  gs = addGoto(b, "s", col("s"));
        setC(b + "/" + gc, 170, y, 0, 0);  setC(b + "/" + gs, 170, y + 45, 0, 0);
        ip = ph(blk).Outport;
        lc = add_line(b, ip, ph(b + "/cos").Inport);
        add_line(b, "cos/1", gc + "/1");  add_line(b, "sin/1", gs + "/1");
        p0 = pos(ip);  p1 = pos(ph(b + "/sin").Inport);
        set_param(lc, "Points", [p0; pos(ph(b + "/cos").Inport)]);
        ls = add_line(b, ip, ph(b + "/sin").Inport);            % branch to sin
        set_param(ls, "Points", [p0; p0(1) + 25, p0(2); p0(1) + 25, p1(2); p1]);
        y = y + 90;
    else
        g = addGoto(b, ins(k), col(ins(k)));
        setC(b + "/" + g, 90, y, 0, 0);
        add_line(b, ins(k) + "/1", g + "/1");
        y = y + 45;
    end
end
% outputs: two product rows and a sum each
xp = 250;  yo = 40;
for j = 1:numel(outs)
    o = outs(j);
    pr = [join(o.t1, " "), join(o.t2, " ")];
    t = {o.t1, o.t2};
    for r = 1:2
        add_block("simulink/Math Operations/Product", b + "/" + pr(r));
        setC(b + "/" + pr(r), xp, yo + 75*(r - 1), 30, 40);
        pin = ph(b + "/" + pr(r)).Inport;
        for i = 1:2
            f = addFrom(b, t{r}(i), col(t{r}(i)));
            q = pos(pin(i));
            setC(b + "/" + f, q(1) - 25 - wid(b + "/" + f), q(2), 0, 0);
            add_line(b, ph(b + "/" + f).Outport, pin(i));
        end
    end
    sm = b + "/" + o.sum;
    add_block("simulink/Math Operations/Sum", sm, "Inputs", o.signs, "IconShape", "round", "ShowName", "off");
    q1 = pos(ph(b + "/" + pr(1)).Outport);
    setC(sm, xp + 100, q1(2), 20, 20);
    add_line(b, ph(b + "/" + pr(1)).Outport, ph(sm).Inport(1));
    q2 = pos(ph(b + "/" + pr(2)).Outport);  s2 = pos(ph(sm).Inport(2));
    l = add_line(b, ph(b + "/" + pr(2)).Outport, ph(sm).Inport(2));
    set_param(l, "Points", [q2; s2(1), q2(2); s2]);
    add_block("simulink/Sinks/Out1", b + "/" + o.name, "Port", num2str(j));
    setC(b + "/" + o.name, xp + 190, q1(2), 30, 14);
    add_line(b, ph(sm).Outport, ph(b + "/" + o.name).Inport);
    yo = yo + 190;
end
end

function setC(blk, x, yc, w, h)
    % left edge x, centre yc; w, h = 0: keep the block's size
    p = get_param(blk, "Position");
    if w == 0, w = p(3) - p(1); h = p(4) - p(2); end
    set_param(blk, "Position", round([x, yc - h/2, x + w, yc + h/2]));
end

function w = wid(blk)
    p = get_param(blk, "Position");  w = p(3) - p(1);
end

function h = ph(blk)
    h = get_param(blk, "PortHandles");
end

function p = pos(port)
    p = get_param(port, "Position");
end
