local ok_harpoon, harpoon = pcall(require, "harpoon")
local ok_mark, mark = pcall(require, "harpoon.mark")
local ok_ui, ui = pcall(require, "harpoon.ui")
if not ok_harpoon or not ok_mark or not ok_ui then
    return
end

vim.keymap.set("n", "<leader>a", mark.add_file)
vim.keymap.set("n", "<C-e>", ui.toggle_quick_menu)

harpoon.setup({
    menu = {
        width = 150,
    }
})
