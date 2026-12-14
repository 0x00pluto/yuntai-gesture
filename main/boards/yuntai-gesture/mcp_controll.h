// mcp_controller.h
#ifndef __MCP_CONTROLLER_H__
#define __MCP_CONTROLLER_H__

#include <string>

// 初始化 MCP 控制器（注册工具）
void Initialize_zyk();

// 发送系统事件通知
void zyk_notify(const std::string& system_message);

#endif