# 实机日志归档说明

原始日志目前保留在机器狗：

```text
/home/unitree/unitree-simple-orbit/runtime/logs/run_20260825_141933.log
/home/unitree/unitree-simple-orbit/runtime/logs/events_20260825_141933.jsonl
/home/unitree/unitree-simple-orbit/runtime/logs/run_20260825_142442.log
/home/unitree/unitree-simple-orbit/runtime/logs/events_20260825_142442.jsonl
/home/unitree/unitree-simple-orbit/runtime/logs/run_20260825_142808.log
/home/unitree/unitree-simple-orbit/runtime/logs/events_20260825_142808.jsonl
```

创建里程碑时机器狗的 SSH 连接超时，未把这六个文件重复提交到 Git。机器狗重新联网后可执行：

```bash
rsync -az \
  --include 'run_20260825_141933.log' \
  --include 'events_20260825_141933.jsonl' \
  --include 'run_20260825_142442.log' \
  --include 'events_20260825_142442.jsonl' \
  --include 'run_20260825_142808.log' \
  --include 'events_20260825_142808.jsonl' \
  --exclude '*' \
  unitree@192.168.123.18:/home/unitree/unitree-simple-orbit/runtime/logs/ \
  docs/milestones/logs/
```

日志文件时间来自机器狗当时未校准的系统时钟；实际测试日期是 2026-08-28。
