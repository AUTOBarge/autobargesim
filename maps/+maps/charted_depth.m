function depth = charted_depth(info)
%CHARTED_DEPTH Depth (m) of depare records: DRVAL1 (shallowest charted depth), else SOUACC, else NaN.
    n = numel(info);
    depth = NaN(n, 1);
    if n == 0
        return;
    end
    if isfield(info, 'DRVAL1')
        depth = reshape([info.DRVAL1], [], 1);
    end
    if isfield(info, 'SOUACC')
        souacc = reshape([info.SOUACC], [], 1);
        missing = isnan(depth);
        depth(missing) = souacc(missing);
    end
end
