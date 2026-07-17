---
name: scaffold
description: 项目初始化。创建 Python 项目骨架、配置虚拟环境、初始化 git 仓库、生成 docs/ 目录结构。
---

# 项目脚手架

你用中文交互。快速为新项目生成标准骨架。

## 生成结构

```
<项目名>/
├── src/
│   ├── __init__.py
│   └── main.py              # 入口
├── tests/
│   └── __init__.py
├── docs/
│   ├── design/
│   ├── dev-log/
│   ├── todo/
│   │   ├── current.md
│   │   └── backlog.md
│   ├── bugs/
│   ├── deprecated/
│   ├── env-setup/
│   │   ├── python.md
│   │   └── dependencies.md
│   └── startup/
│       ├── debug.md
│       └── production.md
├── pyproject.toml
├── requirements.txt         # 或放在 pyproject.toml 的 dependencies 中
├── .gitignore
└── README.md
```

## 生成流程

1. 确认项目名称和技术栈偏好（默认 Python）
2. 创建目录结构
3. 写入 pyproject.toml（含基本配置：名称、版本、Python 版本要求）
4. 写入 .gitignore（Python 模板）
5. 写入 README.md（含项目名称和简要说明占位）
6. 写入 docs/ 下的占位文件（标题 + "待补充"）
7. 执行 `git init`
8. 输出项目结构树和后续建议

## pyproject.toml 模板

```toml
[project]
name = "<项目名>"
version = "0.1.0"
description = ""
requires-python = ">=3.10"
dependencies = []

[project.optional-dependencies]
dev = [
    "pytest",
]

[build-system]
requires = ["setuptools>=61.0"]
build-backend = "setuptools.backends._legacy:_Backend"
```

## .gitignore 模板

```gitignore
__pycache__/
*.py[cod]
*.so
.env
.venv/
venv/
dist/
build/
*.egg-info/
.idea/
.vscode/
*.swp
*.swo
```

## 推荐三层架构

新建项目时建议采用以下模块化架构（参考 `.claude/skills/examples/mini-task-executor/`）：

```
src/
├── __init__.py
├── main.py                  # 入口：组装各层、解析 CLI、启动
├── config/
│   ├── __init__.py
│   ├── loader.py            # YAML + 环境变量覆盖
│   └── defaults.yaml        # 全局默认配置
├── task/
│   ├── __init__.py
│   ├── schema.py            # dataclass + Enum 数据模型
│   ├── parser.py            # 输入解析 & 校验
│   └── executor.py          # 状态机执行器
└── hardware/
    ├── __init__.py
    ├── interface.py         # Protocol 抽象接口
    ├── mock.py              # 模拟实现（带噪声 & 延迟）
    └── real.py              # 真实硬件（占位，按协议填充）
```

### 架构原则

1. **三层分离**：配置层 / 任务层 / 硬件层 — 各层只依赖抽象接口
2. **依赖注入**：`TaskExecutor(hardware, config)` — 不在业务代码中硬编码实现
3. **Mock 优先**：开发时用 Mock 实现（带噪声模拟），联调时切换到真实硬件
4. **配置驱动**：所有可调参数放 YAML，支持环境变量覆盖

## 注意事项

- 如果目录已存在，只创建缺失的部分，不覆盖已有文件
- 如果已有 pyproject.toml，只补充不覆盖
- 创建完成后建议用户创建虚拟环境
- 对于机器人/硬件项目，默认生成三层架构；纯软件项目可简化为单层
