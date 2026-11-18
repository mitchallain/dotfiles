local ok, ts_context = pcall(require, 'treesitter-context')
if not ok then
    return
end

ts_context.setup{
    enable = true,
    max_lines = 6,
    trim_scope = 'outer',
    min_window_height = 0,
    zindex = 20,
    mode = 'cursor',
    separator = nil,
}
