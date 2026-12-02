function lagBlk(sys, name, T, y0)
    % first-order lag y(k) = p*y(k-1) + (1-p)*u(k), p = 1 - Ts/T, initial output y0
    % (Ts: ctrlStep, HPP_Ts in the asset controllers)
    nb(sys, "lag", name, "PoleZ", "1 - " + ctrlStep(sys) + "/" + T, "ICPrevOutput", y0);
end
