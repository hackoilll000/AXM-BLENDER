#ifndef AXM_MCP_H
#define AXM_MCP_H

#include "axm_pool.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Run native JSON-RPC 2.0 MCP Server over stdin/stdout (22 live tools). */
int axm_mcp_serve_stdio(axm_pool* pool);

/* Return number of registered MCP tools. */
int axm_mcp_tool_count(void);

#ifdef __cplusplus
}
#endif

#endif
