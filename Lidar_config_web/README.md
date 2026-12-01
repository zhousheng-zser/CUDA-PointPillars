# Lidar Config Web

Inno 激光雷达 `config-inno.json` 可视化编辑与下发工具。

## 启动

```bash
cd /home/nvidia/zser/Lidar_config_web
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python scripts/init_password.py   # 默认密码 3edcVFR$
.venv/bin/uvicorn backend.app:app --host 0.0.0.0 --port 8787
```

浏览器打开：`http://<host>:8787/`

## 功能

- 数据源：在线 Inno（UDP 8010）或本地 `.inno_pc`
- 抽帧后可 **1 FPS** 播放点云序列，选定标准帧
- 3D 编辑 ROI / 车道线 / 测速线 / 外参 / 地平面
- 下发到 `/home/nvidia/zser/point_cloud_detect/config/config-inno.json`（需密码，自动备份）
- Hesai 页签仅占位

## 密码

二进制文件 `deploy_password.bin`（`LCPW` + 长度 + UTF-8）。修改：

```bash
.venv/bin/python scripts/init_password.py '新密码'
```
