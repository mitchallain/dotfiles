local ok, obsidian = pcall(require, "obsidian")
if not ok then
    return
end

local function load_notes_config()
    local config_home = vim.env.XDG_CONFIG_HOME
    if not config_home or config_home == "" then
        config_home = vim.fn.expand("~/.config")
    end
    local path = config_home .. "/notes.json"
    local f = io.open(path, "r")
    if not f then
        return {}
    end
    local content = f:read("*a")
    f:close()
    local decoded_ok, data = pcall(vim.json.decode, content)
    if decoded_ok and type(data) == "table" then
        return data
    end
    return {}
end

local cfg = load_notes_config()

obsidian.setup({
    workspaces = {
        {
            name = cfg.workspace_name or "work",
            path = cfg.vault or "~/notes",
        },
    },
    daily_notes = {
        folder = cfg.daily_folder or "03-daily",
        date_format = cfg.daily_date_format or "%Y/%Y-%m-%d",
        template = cfg.daily_template or "00-meta/templates/daily-notes.md",
    },
    templates = {
        folder = cfg.templates_folder or "00-meta/templates",
        date_format = "%Y-%m-%d",
        time_format = "%H:%M",
    },
    ui = {
        enable = false,
    },
    disable_frontmatter = true,
    mappings = {
        -- Overrides the 'gf' mapping to work on markdown/wiki links within your vault.
        ["gf"] = {
            action = function()
                return require("obsidian").util.gf_passthrough()
            end,
            opts = { noremap = false, expr = true, buffer = true },
        },
        -- Smart action depending on context, either follow link or toggle checkbox.
        ["<cr>"] = {
            action = function()
                return require("obsidian").util.smart_action()
            end,
            opts = { buffer = true, expr = true },
        },
    },
})

local opts = { noremap = true, silent = true }
vim.keymap.set("n", "<leader>jj", "<cmd>ObsidianToday<cr>", opts)
vim.keymap.set("n", "<leader>jk", "<cmd>ObsidianYesterday<cr>", opts)
