function e = netBusElements()
    % elements of the network bus to the plants: v, i per asset (the
    % measurement for its converter control: filter voltage [pu] and
    % converter current [system pu], network frame, one step old; in the
    % nodal network the terminal voltage and the injected current), the
    % plant powers into the busbar [W, var], busbar voltage and phasor,
    % grid frequency
    e = ["v_re", "v_im", "P_plant", "Q_plant", "V_bus", "f", "V_bus_re", "V_bus_im", "i_re", "i_im"];
end
