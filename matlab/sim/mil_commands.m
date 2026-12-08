function cmd_in = mil_commands(events, ts)
%MIL_COMMANDS Turn a run_mil_script-style event list into the [t enable mode pos vel tau tau_ff clear seq] matrix
%fed to the model's "Commands" From Workspace block (Interpolate off, sampled at Ts).
%   Row times are moved half a tick early so a command at t lands on the controller tick at t regardless of
%   floating-point rounding of k*Ts. A new set-point bumps seq, which is what makes the controller latch it.
cmd = [0 0 0 0 0 0 0 0];
cmd_in = [0 cmd];
seq = 0;
for k = 1:numel(events)
    ev = events{k};
    switch ev{2}
        case 'enable', cmd(1) = 1;
        case 'disable', cmd(1) = 0;
        case 'pos', cmd(2) = 0; cmd(3) = ev{3}; seq = seq + 1;
        case 'vel', cmd(2) = 1; cmd(4) = ev{3}; seq = seq + 1;
        case 'tau', cmd(2) = 2; cmd(5) = ev{3}; seq = seq + 1;
        otherwise, error('mil_commands:event', 'unknown event %s', ev{2});
    end
    cmd(8) = seq;
    t = max(ev{1} - ts / 2, 0);
    if t <= cmd_in(end, 1)
        cmd_in(end, :) = [cmd_in(end, 1) cmd];
    else
        cmd_in(end + 1, :) = [t cmd]; %#ok<AGROW>
    end
end
end
