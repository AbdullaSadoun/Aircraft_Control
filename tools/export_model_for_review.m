function outFiles = export_model_for_review(modelName, varargin)
%EXPORT_MODEL_FOR_REVIEW Write a readable summary of a Simulink model.
%
%   Simulink .slx files are binary, so they cannot be pasted into a chat or
%   diffed easily. This tool loads a model and writes a plain text summary
%   (and optionally an XML version) listing:
%     * model configuration (solver, step size, stop time)
%     * every block: path, type, mask type and its key dialog parameters
%     * every signal connection: source block/port -> destination block/port
%     * unconnected ports, which are a common cause of simulation errors
%
%   The output lands in an "exports" folder at the repository root, ready to
%   attach to an issue, a pull request or an AI assistant conversation.
%
%   Usage:
%     export_model_for_review('MyModel')
%     export_model_for_review('MyModel', 'Format', 'xml')
%     export_model_for_review('path/to/MyModel.slx', 'OutputDir', 'C:\temp')
%
%   Options (name/value pairs):
%     'Format'       'txt' | 'xml' | 'both'   (default 'both')
%     'OutputDir'    folder for the files      (default <repo>/exports)
%     'MaxParamChars' truncate long parameter values to this many
%                    characters                (default 300)
%
%   Returns a cell array with the paths of the files written.

    p = inputParser;
    p.addRequired('modelName', @(x) ischar(x) || isstring(x));
    p.addParameter('Format', 'both', @(x) any(strcmpi(x, {'txt', 'xml', 'both'})));
    p.addParameter('OutputDir', '', @(x) ischar(x) || isstring(x));
    p.addParameter('MaxParamChars', 300, @(x) isnumeric(x) && isscalar(x) && x > 0);
    p.parse(modelName, varargin{:});
    opts = p.Results;

    % Accept either a model name on the path or a path to a .slx/.mdl file.
    modelName = char(modelName);
    [~, name, ext] = fileparts(modelName);
    if ~isempty(ext)
        modelFile = modelName;
    else
        modelFile = name;
    end
    wasLoaded = bdIsLoaded(name);
    load_system(modelFile);
    model = name;
    cleanup = onCleanup(@() closeIfWeOpened(model, wasLoaded)); %#ok<NASGU>

    outDir = char(opts.OutputDir);
    if isempty(outDir)
        repoRoot = fileparts(fileparts(mfilename('fullpath')));
        outDir = fullfile(repoRoot, 'exports');
    end
    if ~exist(outDir, 'dir')
        mkdir(outDir);
    end

    info = collectModelInfo(model, opts.MaxParamChars);

    outFiles = {};
    fmt = lower(opts.Format);
    if any(strcmp(fmt, {'txt', 'both'}))
        f = fullfile(outDir, [model '_review.txt']);
        writeText(info, f);
        outFiles{end+1} = f;
    end
    if any(strcmp(fmt, {'xml', 'both'}))
        f = fullfile(outDir, [model '_review.xml']);
        writeXml(info, f);
        outFiles{end+1} = f;
    end

    fprintf('Exported %d blocks and %d connections from "%s":\n', ...
        numel(info.blocks), numel(info.connections), model);
    fprintf('  %s\n', outFiles{:});
end

%% ------------------------------------------------------------------------
function info = collectModelInfo(model, maxChars)
    info.model = model;
    info.exportedOn = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
    info.matlabVersion = version;

    % Model configuration
    cfgNames = {'SolverType', 'Solver', 'FixedStep', 'MaxStep', 'StartTime', ...
                'StopTime', 'RelTol', 'AbsTol'};
    info.config = struct('name', {}, 'value', {});
    for k = 1:numel(cfgNames)
        try
            v = valueToString(get_param(model, cfgNames{k}), maxChars);
            info.config(end+1) = struct('name', cfgNames{k}, 'value', v);
        catch
            % Parameter not available for this solver/version, skip it.
        end
    end

    % Blocks (look inside masks and library links so nothing is hidden)
    blockPaths = find_system(model, 'LookUnderMasks', 'all', ...
        'FollowLinks', 'on', 'Type', 'Block');

    info.blocks = struct('path', {}, 'type', {}, 'maskType', {}, ...
                         'params', {}, 'unconnected', {});
    info.connections = struct('signal', {}, 'srcBlock', {}, 'srcPort', {}, ...
                              'dstBlock', {}, 'dstPort', {});

    for i = 1:numel(blockPaths)
        bp = blockPaths{i};
        b.path = cleanName(bp);
        b.type = get_param(bp, 'BlockType');
        b.maskType = '';
        try
            if strcmp(get_param(bp, 'Mask'), 'on')
                b.maskType = get_param(bp, 'MaskType');
            end
        catch
        end
        b.params = blockParams(bp, maxChars);
        [conns, unconnected] = blockConnections(bp);
        b.unconnected = unconnected;
        info.blocks(end+1) = b;
        info.connections = [info.connections, conns];
    end
end

%% ------------------------------------------------------------------------
function params = blockParams(bp, maxChars)
% Dialog parameters are the values a user sets in the block dialog, which
% are the ones that matter for debugging (gains, transfer functions, limits).
    params = struct('name', {}, 'value', {});
    try
        dp = get_param(bp, 'DialogParameters');
    catch
        dp = [];
    end
    if isempty(dp) || ~isstruct(dp)
        return;
    end
    names = fieldnames(dp);
    for k = 1:numel(names)
        try
            v = valueToString(get_param(bp, names{k}), maxChars);
        catch
            continue;
        end
        if isempty(v)
            continue;
        end
        params(end+1) = struct('name', names{k}, 'value', v); %#ok<AGROW>
    end
end

%% ------------------------------------------------------------------------
function [conns, unconnected] = blockConnections(bp)
% Walk this block's output ports and follow each line to every destination,
% including branches. Also record ports with no line attached.
    conns = struct('signal', {}, 'srcBlock', {}, 'srcPort', {}, ...
                   'dstBlock', {}, 'dstPort', {});
    unconnected = {};
    ph = get_param(bp, 'PortHandles');

    srcPorts = [ph.Outport(:); ph.State(:)];
    for k = 1:numel(srcPorts)
        line = get_param(srcPorts(k), 'Line');
        srcLabel = portLabel(srcPorts(k));
        if line == -1
            unconnected{end+1} = srcLabel; %#ok<AGROW>
            continue;
        end
        sigName = cleanName(get_param(line, 'Name'));
        dsts = get_param(line, 'DstPortHandle');
        dsts = dsts(dsts ~= -1);
        if isempty(dsts)
            unconnected{end+1} = [srcLabel ' (line has no destination)']; %#ok<AGROW>
        end
        for d = 1:numel(dsts)
            conns(end+1) = struct( ...
                'signal', sigName, ...
                'srcBlock', cleanName(bp), ...
                'srcPort', srcLabel, ...
                'dstBlock', cleanName(get_param(dsts(d), 'Parent')), ...
                'dstPort', portLabel(dsts(d))); %#ok<AGROW>
        end
    end

    dstFields = {'Inport', 'Enable', 'Trigger', 'Ifaction', 'Reset'};
    for f = 1:numel(dstFields)
        if ~isfield(ph, dstFields{f})
            continue;
        end
        hs = ph.(dstFields{f});
        for k = 1:numel(hs)
            if get_param(hs(k), 'Line') == -1
                unconnected{end+1} = portLabel(hs(k)); %#ok<AGROW>
            end
        end
    end
end

function s = portLabel(h)
    s = sprintf('%s %d', get_param(h, 'PortType'), get_param(h, 'PortNumber'));
end

%% ------------------------------------------------------------------------
function writeText(info, file)
    fid = fopen(file, 'w', 'n', 'UTF-8');
    if fid < 0
        error('export_model_for_review:cannotWrite', 'Cannot write %s', file);
    end
    c = onCleanup(@() fclose(fid));

    fprintf(fid, 'SIMULINK MODEL REVIEW EXPORT\n');
    fprintf(fid, 'Model:    %s\n', info.model);
    fprintf(fid, 'Exported: %s\n', info.exportedOn);
    fprintf(fid, 'MATLAB:   %s\n', info.matlabVersion);
    fprintf(fid, 'Blocks: %d   Connections: %d\n\n', ...
        numel(info.blocks), numel(info.connections));

    fprintf(fid, '== CONFIGURATION ==\n');
    for k = 1:numel(info.config)
        fprintf(fid, '  %-12s = %s\n', info.config(k).name, info.config(k).value);
    end

    fprintf(fid, '\n== BLOCKS ==\n');
    for i = 1:numel(info.blocks)
        b = info.blocks(i);
        if isempty(b.maskType)
            fprintf(fid, '\n[%s] %s\n', b.type, b.path);
        else
            fprintf(fid, '\n[%s, mask: %s] %s\n', b.type, b.maskType, b.path);
        end
        for k = 1:numel(b.params)
            fprintf(fid, '    %s = %s\n', b.params(k).name, b.params(k).value);
        end
        for k = 1:numel(b.unconnected)
            fprintf(fid, '    !! UNCONNECTED: %s\n', b.unconnected{k});
        end
    end

    fprintf(fid, '\n== CONNECTIONS ==\n');
    fprintf(fid, '(source block : port  ->  destination block : port  [signal name])\n');
    for i = 1:numel(info.connections)
        cn = info.connections(i);
        sig = '';
        if ~isempty(cn.signal)
            sig = sprintf('  [%s]', cn.signal);
        end
        fprintf(fid, '%s : %s  ->  %s : %s%s\n', ...
            cn.srcBlock, cn.srcPort, cn.dstBlock, cn.dstPort, sig);
    end

    fprintf(fid, '\n== UNCONNECTED PORTS ==\n');
    n = 0;
    for i = 1:numel(info.blocks)
        for k = 1:numel(info.blocks(i).unconnected)
            fprintf(fid, '%s : %s\n', info.blocks(i).path, info.blocks(i).unconnected{k});
            n = n + 1;
        end
    end
    if n == 0
        fprintf(fid, '(none)\n');
    end
end

%% ------------------------------------------------------------------------
function writeXml(info, file)
    fid = fopen(file, 'w', 'n', 'UTF-8');
    if fid < 0
        error('export_model_for_review:cannotWrite', 'Cannot write %s', file);
    end
    c = onCleanup(@() fclose(fid));
    x = @xmlEscape;

    fprintf(fid, '<?xml version="1.0" encoding="UTF-8"?>\n');
    fprintf(fid, '<model name="%s" exported="%s" matlab="%s">\n', ...
        x(info.model), x(info.exportedOn), x(info.matlabVersion));

    fprintf(fid, '  <configuration>\n');
    for k = 1:numel(info.config)
        fprintf(fid, '    <param name="%s">%s</param>\n', ...
            x(info.config(k).name), x(info.config(k).value));
    end
    fprintf(fid, '  </configuration>\n');

    fprintf(fid, '  <blocks count="%d">\n', numel(info.blocks));
    for i = 1:numel(info.blocks)
        b = info.blocks(i);
        fprintf(fid, '    <block path="%s" type="%s"', x(b.path), x(b.type));
        if ~isempty(b.maskType)
            fprintf(fid, ' maskType="%s"', x(b.maskType));
        end
        fprintf(fid, '>\n');
        for k = 1:numel(b.params)
            fprintf(fid, '      <param name="%s">%s</param>\n', ...
                x(b.params(k).name), x(b.params(k).value));
        end
        for k = 1:numel(b.unconnected)
            fprintf(fid, '      <unconnected port="%s"/>\n', x(b.unconnected{k}));
        end
        fprintf(fid, '    </block>\n');
    end
    fprintf(fid, '  </blocks>\n');

    fprintf(fid, '  <connections count="%d">\n', numel(info.connections));
    for i = 1:numel(info.connections)
        cn = info.connections(i);
        fprintf(fid, ['    <connection signal="%s" srcBlock="%s" srcPort="%s" ' ...
                      'dstBlock="%s" dstPort="%s"/>\n'], ...
            x(cn.signal), x(cn.srcBlock), x(cn.srcPort), x(cn.dstBlock), x(cn.dstPort));
    end
    fprintf(fid, '  </connections>\n');
    fprintf(fid, '</model>\n');
end

%% ------------------------------------------------------------------------
function s = valueToString(v, maxChars)
    if ischar(v)
        s = v;
    elseif isstring(v)
        s = char(strjoin(v, ', '));
    elseif isnumeric(v) || islogical(v)
        s = mat2str(v);
    elseif iscell(v)
        parts = cellfun(@(e) valueToString(e, maxChars), v, 'UniformOutput', false);
        s = ['{' strjoin(parts, ', ') '}'];
    else
        s = sprintf('<%s>', class(v));
    end
    s = cleanName(s);
    if numel(s) > maxChars
        s = [s(1:maxChars) ' ...(truncated)'];
    end
end

function s = cleanName(s)
% Block names can contain line breaks; flatten them so each entry is one line.
    s = regexprep(char(s), '\s*[\r\n]+\s*', ' ');
end

function s = xmlEscape(s)
    s = strrep(s, '&', '&amp;');
    s = strrep(s, '<', '&lt;');
    s = strrep(s, '>', '&gt;');
    s = strrep(s, '"', '&quot;');
end

function closeIfWeOpened(model, wasLoaded)
    if ~wasLoaded && bdIsLoaded(model)
        close_system(model, 0);
    end
end
