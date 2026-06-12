% removeDuplicateRows.m
function out = removeDuplicateRows(path)
% REMOVEDUPLICATEROWS - Utility to remove consecutive duplicate waypoints
    if isempty(path)
        out = path;
        return;
    end
    [~, idx] = unique(path, 'rows', 'stable');
    out = path(idx, :);
end