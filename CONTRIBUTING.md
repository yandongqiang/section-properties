# 贡献指南 Contributing

欢迎 issue 与 PR。几点约定：

- **规范系数必须标注来源与核实状态**（verified / partial），partial
  系数必须可在 GUI 中修改并给出默认值；不要凭记忆编造条文号。
- 新命令只进 Ribbon + 命令面板（经典菜单已冻结）。
- 界面字符串走 `tr()` / `trf!` 并补中文条目（`crates/nx-i18n`），
  中英双语覆盖率保持 100%。
- 提交前跑 `cargo fmt --all` 与受影响 crate 的 release 测试；
  GUI 改动请附截图。
- 版本号只改根 `Cargo.toml` 的 `workspace.package.version`。

Issues and PRs are welcome. Design-code coefficients must carry a source
and verification status (verified/partial) and stay GUI-editable; new
commands go to the Ribbon + command palette only (classic menu is frozen);
UI strings go through `tr()`/`trf!` with Chinese entries; run `cargo fmt`
and the affected crates' release tests before submitting.
