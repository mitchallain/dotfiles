-- from https://github.com/craftzdog/dotfiles-public/blob/1c58c37e96cd5f451d7f43ac1a3b3c5807752ad9/.config/nvim/after/plugin/neosolarized.rc.lua
local ok, neosolarized = pcall(require, "neosolarized")
if not ok then
    return
end

neosolarized.setup({
    comment_italics = true,
})
