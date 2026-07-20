"""DDS ChannelFactory 一次性初始化。"""

from __future__ import annotations

import os

_INITIALIZED = False


def init_dds(network_interface: str | None = None, domain_id: int = 0) -> None:
    """初始化 unitree_sdk2py ChannelFactory。

    network_interface: 网卡名；None 时读环境变量 UNLOAD_NETWORK_INTERFACE，再退回 None（默认路由）。
    """
    global _INITIALIZED
    if _INITIALIZED:
        return
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    iface = network_interface or os.environ.get("UNLOAD_NETWORK_INTERFACE") or None
    if iface:
        ChannelFactoryInitialize(domain_id, iface)
    else:
        ChannelFactoryInitialize(domain_id)
    _INITIALIZED = True
