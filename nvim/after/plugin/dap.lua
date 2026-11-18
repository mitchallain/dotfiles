local ok_dap, dap = pcall(require, "dap")
local ok_dapui, dapui = pcall(require, "dapui")
if not ok_dap or not ok_dapui then
  return
end
dapui.setup()

local ok_dap_py, dap_python = pcall(require, "dap-python")
if ok_dap_py then
  local python_path = vim.fn.exepath("python3")
  dap_python.setup(python_path ~= "" and python_path or "python3")
end
table.insert(dap.configurations.python, {
  type = 'python',
  request = 'attach',
  name = 'Attach local',
  host = '127.0.0.1',
  port = 5678,
})

table.insert(dap.configurations.python, {
  type = 'python',
  request = 'attach',
  name = 'Attach to process',
  pid = require('dap.utils').pick_process,
  host = '127.0.0.1',
  port = 5678,
})

-- attach to local debugpy and run
vim.keymap.set("n", "<leader>dl", ":lua require'dap'.run_last()<CR>")

vim.keymap.set("n", "<leader>dc", ":lua require'dap'.continue()<CR>")
vim.keymap.set("n", "<leader>dn", ":lua require'dap'.step_over()<CR>") -- next
vim.keymap.set("n", "<leader>ds", ":lua require'dap'.step_into()<CR>") -- step
vim.keymap.set("n", "<leader>dr", ":lua require'dap'.step_out()<CR>") -- return

vim.keymap.set("n", "<leader>db", ":lua require'dap'.toggle_breakpoint()<CR>")
vim.keymap.set("n", "<leader>dx", ":lua require'dap'.clear_breakpoints()<CR>")
vim.keymap.set("n", "<leader>dB", ":lua require'dap'.set_breakpoint(vim.fn.input('Breakpoint condition: '))<CR>")
vim.keymap.set("n", "<leader>dp", ":lua require'dap'.repl.open()<CR>")

vim.keymap.set("n", "<leader>dR", ":lua require'dap'.run()<CR>")
vim.keymap.set("n", "<leader>du", ":lua require'dapui'.toggle()<CR>")

vim.keymap.set("n", "<leader>dt", ":lua require'dap-python'.test_method()<CR>")

dap.listeners.after.event_initialized["dapui_config"] = function()
  dapui.open()
end
dap.listeners.before.event_terminated["dapui_config"] = function()
  dapui.close()
end
dap.listeners.before.event_exited["dapui_config"] = function()
  dapui.close()
end

local ok_vt, dap_vt = pcall(require, "nvim-dap-virtual-text")
if ok_vt then
  dap_vt.setup()
end
