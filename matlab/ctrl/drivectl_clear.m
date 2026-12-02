function [s, left] = drivectl_clear(s)
%DRIVECTL_CLEAR Clear latched faults (dc_drive_clear_faults). left = true if the drive left FAULT.
s.faults = 0;
s.enable_req = false;
left = (s.state == 4);
if left
    s.state = 0;
    s.phase_tick = 0;
end
end
