-- nabla.nvim configuration
-- Floating LaTeX equation renderer for markdown files

-- Keymaps for markdown files
vim.api.nvim_create_autocmd("FileType", {
  group = vim.api.nvim_create_augroup("mallain_nabla", { clear = true }),
  pattern = "markdown",
  callback = function()
    -- Show LaTeX equation in floating window
    vim.keymap.set('n', '<leader>p', function()
      local ok, nabla = pcall(require, "nabla")
      if ok then nabla.popup() end
    end, { buffer = true, desc = "Show LaTeX equation popup" })

    -- Enable virtual text rendering of equations
    vim.keymap.set('n', '<leader>pe', function()
      local ok, nabla = pcall(require, "nabla")
      if ok then nabla.enable_virt() end
    end, { buffer = true, desc = "Enable LaTeX virtual text" })

    -- Disable virtual text rendering of equations
    vim.keymap.set('n', '<leader>pd', function()
      local ok, nabla = pcall(require, "nabla")
      if ok then nabla.disable_virt() end
    end, { buffer = true, desc = "Disable LaTeX virtual text" })
  end,
})
