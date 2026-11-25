# Blender 안에서: mcp-for-blender 애드온(addon.py, PyPI 2.3.1 sdist 에서 꺼내 확인한 것)을 설치·켜고
# 소켓 서버(localhost:9876)를 띄운다. 사용: xvfb-run -a blender --python start_addon.py
import bpy, os
ADDON = os.path.expanduser("~/opt/blender-mcp/src/mcp_for_blender-2.3.1/addon.py")
bpy.ops.preferences.addon_install(filepath=ADDON, overwrite=True)
bpy.ops.preferences.addon_enable(module="addon")
bpy.ops.blendermcp.start_server()
print("MCP_ADDON_READY", flush=True)
