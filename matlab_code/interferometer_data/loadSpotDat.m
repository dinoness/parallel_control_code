function [Z_spot, x_mm, y_mm, meta] = loadSpotDat(filepath)
% loadSpotDat 高速读取 surface_match_diff.m 导出的二进制抛光斑 .dat 文件
%
% 用法：
%   [Z_spot, x_mm, y_mm, meta] = loadSpotDat('spot_xxx.dat');
%
% 输出：
%   Z_spot : ny × nx double 矩阵，正值去除深度（单位由 meta.unit 指定，默认 'nm'），无 NaN
%   x_mm   : 1 × nx 物理 X 坐标向量（mm，以抛光斑中心为原点 0）
%   y_mm   : 1 × ny 物理 Y 坐标向量（mm，以抛光斑中心为原点 0）
%   meta   : 结构体，包含 px_mm、px_per_mm、peak_depth_nm、removal_vol_mm3、unit、源文件信息等

    assert(isfile(filepath), '找不到抛光斑数据文件: %s', filepath);

    fid = fopen(filepath, 'r', 'ieee-le');
    assert(fid > 0, '无法打开文件: %s', filepath);
    cleanupObj = onCleanup(@() fclose(fid));

    magic = char(fread(fid, 8, 'uint8=>uint8')');
    assert(strcmp(magic, 'SPOTDAT1'), ...
        '文件 %s 不是有效的抛光斑二进制 .dat 格式 (magic=%s)', filepath, magic);

    version         = fread(fid, 1, 'uint32');
    ny              = double(fread(fid, 1, 'uint32'));
    nx              = double(fread(fid, 1, 'uint32'));
    px_mm           = fread(fid, 1, 'float64');
    x0_mm           = fread(fid, 1, 'float64');
    y0_mm           = fread(fid, 1, 'float64');
    peak_depth_nm   = fread(fid, 1, 'float64');
    removal_vol_mm3 = fread(fid, 1, 'float64');
    unit_code       = fread(fid, 1, 'uint32');
    dtype_code      = fread(fid, 1, 'uint32');
    fread(fid, 64, 'uint8'); % 预留字段

    meta_len = fread(fid, 1, 'uint32');
    meta_json = '';
    if meta_len > 0
        raw_bytes = fread(fid, double(meta_len), 'uint8=>uint8')';
        meta_json = native2unicode(raw_bytes, 'UTF-8');
    end

    if dtype_code == 1
        Z_spot = fread(fid, [ny, nx], 'float64');
    elseif dtype_code == 2
        Z_spot = double(fread(fid, [ny, nx], 'float32'));
    else
        error('不支持的数据类型代码: %d', dtype_code);
    end

    x_mm = x0_mm + (0:(nx - 1)) * px_mm;
    y_mm = y0_mm + (0:(ny - 1)) * px_mm;

    unit_map = {'nm', 'mm', 'mm/min'};
    if unit_code >= 1 && unit_code <= numel(unit_map)
        unit_str = unit_map{unit_code};
    else
        unit_str = 'unknown';
    end

    meta = struct();
    if ~isempty(meta_json)
        try
            meta = jsondecode(meta_json);
        catch
            meta.raw_json = meta_json;
        end
    end
    meta.version         = version;
    meta.ny              = ny;
    meta.nx              = nx;
    meta.px_mm           = px_mm;
    meta.px_per_mm       = 1 / px_mm;
    meta.x0_mm           = x0_mm;
    meta.y0_mm           = y0_mm;
    meta.peak_depth_nm   = peak_depth_nm;
    meta.removal_vol_mm3 = removal_vol_mm3;
    meta.unit            = unit_str;
    meta.filepath        = filepath;
end
