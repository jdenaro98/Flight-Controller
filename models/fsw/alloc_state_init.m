function s = alloc_state_init(alloc)
%ALLOC_STATE_INIT Initial allocation state (all of it, in one struct).
%   s = alloc_state_init(alloc). Numeric fields take the class of alloc.dt
%   (single in the model, double in the numerics test). The model holds s
%   in one Unit Delay (bus AllocState, made by alloc_buses.m). Allocation
%   is a static map; the only state is what a skipped step needs.
s.u_prev = zeros(8, 1, 'like', alloc.dt);  % last motor commands (repeated on a non-finite demand)
s.nonfinite_count = uint32(0);             % steps skipped on non-finite inputs
end
