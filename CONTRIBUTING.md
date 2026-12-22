# 贡献与二次复刻回传指南（Contributing）

欢迎提交 PR 补充你的复刻适配代码、新车实测数据、硬件接线图或 Bug 修复！提交前请遵循以下 4 条基本规范：

1. **保护已实机验收基线**：不要在无实机日志佐证的情况下直接改写 `firmware/k230_vision/26h.py` 或 `firmware/mspm0_chassis/app_config.h` 中已获奖的实车参数；新平台的适配与实测结果请提交到独立分支/目录或归档到 `docs/records/`。
2. **多端协议同步**：若改动 8 字节串口协议（`0xA5 0x5A ... XOR`）或状态码 `0~10`，须同步更新 `firmware/mspm0_chassis/k230_link.*`、`firmware/k230_vision/26h.py`、`upgrade_maixcam2/main_maixcam2*.py` 及 `docs/02_protocol_mspm0_k230.md`。
3. **零隐私凭据**：严禁提交真实 Wi-Fi 密码、SSH 密钥、Token 或含个人用户名的本地绝对路径。
4. **提交前跑通全部本地离线校验**（与 `.github/workflows/ci.yml` 一致）：

```bash
python -c "import os, py_compile; [py_compile.compile(os.path.join(r, f), doraise=True) for r, _, fs in os.walk('.') if '.git' not in r.split(os.sep) for f in fs if f.endswith('.py')]; print('py_compile OK')"
python upgrade_maixcam2/test_offline_logic.py
python upgrade_maixcam2/sim_verify_v2.py
python -m unittest discover -s simulation -v
node --check tools/web_record/server.js
node --check tools/web_record/public/app.js
```

> 更多架构约束与排障规范详见根目录 [`AGENTS.md`](AGENTS.md)。本仓库采用 [`MITNC-1.0`](LICENSE) 许可协议。
