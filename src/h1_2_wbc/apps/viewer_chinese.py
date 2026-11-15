"""Chinese presentation adapter for this project's Newton viewer instance.

Keep upstream packages, callback keys and ImGui widget IDs unchanged.
"""
from pathlib import Path
import re

LABELS = {
    'Pause Rendering': '暂停画面刷新', 'Image frozen': '画面已冻结',
    'Pause': '暂停仿真', 'Step': '单步', 'Reset': '重置',
    'Model Information': '模型信息', 'Visualization': '可视化',
    'Example Options': '任务操作', 'Rendering Options': '渲染设置',
    'Controls': '视角与快捷键', 'Controls:': '操作说明：',
    'Wind': '风场', 'Wind Amplitude': '风力幅度', 'Wind Period': '风周期',
    'Wind Frequency': '风频率', 'Wind Direction': '风向',
    'Selection API': '对象选择', 'Show Joints': '显示关节', 'Joint Scale': '关节尺寸',
    'Show Contacts': '显示接触', 'Normal': '接触法向', 'Contact Mode': '接触圆盘',
    'Force': '接触力', 'Contact Relative Scale': '接触显示比例',
    'Force Relative Scale': '接触力比例', 'Arrow Thickness': '箭头粗细',
    'Show Particles': '显示粒子', 'Show Springs': '显示弹簧',
    'Show Center of Mass': '显示质心', 'COM Scale': '质心尺寸',
    'Show Cloth': '显示布料', 'Show Collision': '显示碰撞几何',
    'Show Edges': '显示边线', 'Gap + Margin': '间隙与边距',
    'Wireframe Width (px)': '线框宽度（像素）', 'Show Visual': '显示外观模型',
    'Show Ground': '显示地面', 'Show Inertia Boxes': '显示惯量包围盒',
    'VSync': '垂直同步', 'Sky': '天空', 'Shadows': '阴影', 'Wireframe': '线框',
    'Light Color': '灯光颜色', 'Sky Color': '天空颜色', 'Ground Color': '地面颜色',
    'Layers': '图层', 'WASD - Move camera': 'WASD：移动相机',
    'QE - Pan up/down': 'Q/E：上下移动', 'Left Click - Look around': '鼠标左键：转动视角',
    'Right Click - Pick objects': '鼠标右键：拖动物体', 'Middle Click - Orbit': '鼠标中键：环绕模型',
    'Shift + Middle Click - Pan': 'Shift + 中键：平移视角',
    'Ctrl + Middle Click - Dolly': 'Ctrl + 中键：前后移动', 'Scroll - Dolly': '滚轮：前后移动',
    'Ctrl + Scroll - FOV zoom': 'Ctrl + 滚轮：调整视场角',
    'Space - Pause/Resume': '空格：暂停 / 继续', '. - Step one frame (when paused)': '.：暂停时单步运行',
    'H - Toggle UI': 'H：显示 / 隐藏面板', 'F - Frame camera around model': 'F：将模型置于视野中央',
    'Task succeeded': '任务成功', 'Task failed': '任务失败',
}
STAGES = {'WAIT_COMMAND': '等待开灯 / 关灯指令', 'OBSERVE_SWITCH': '识别开关', 'ALIGN_SWITCH': '对准开关',
          'APPROACH_SWITCH': '接近开关', 'PRESS': '按压', 'RETRACT': '撤回手臂',
          'VERIFY_SWITCH': '视觉确认', 'DONE': '完成', 'FAILED': '失败'}


def translate(text):
    if text in LABELS:
        return LABELS[text]
    for source, target in [('Up Axis:', '竖直轴：'), ('World 0 Gravity:', '世界重力：'),
                           ('Global Gravity:', '全局重力：'), ('Position:', '相机位置：'),
                           ('FOV:', '视场角：'), ('Pitch:', '俯仰角：'), ('Yaw:', '偏航角：')]:
        if text.startswith(source):
            return text.replace(source, target, 1).replace(' deg', ' 度')
    if text.startswith('Newton Viewer v'):
        return text.replace('Newton Viewer v', 'Newton 调试面板 v', 1)
    match = re.fullmatch(r'(Reset|Open hand|Close hand) (\[.*\])', text)
    if match:
        return {'Reset': '重置', 'Open hand': '张手', 'Close hand': '闭手'}[match[1]] + ' ' + match[2]
    return text


class ChineseImGui:
    """Translate display arguments without rewriting application identifiers."""
    _widgets = {'begin', 'button', 'checkbox', 'collapsing_header', 'slider_float',
                'slider_float3', 'color_edit3', 'combo'}
    _texts = {'text', 'text_wrapped', 'text_disabled', 'separator_text', 'set_tooltip'}

    def __init__(self, original):
        self.original = original

    def __getattr__(self, name):
        function = getattr(self.original, name)
        if name not in self._widgets | self._texts:
            return function
        def localized(*args, **kwargs):
            if args and isinstance(args[0], str):
                original = args[0]
                label = translate(original)
                if label != original and name in self._widgets:
                    # ### resets the ImGui hash to the original ID.
                    label += '###' + original
                args = (label, *args[1:])
            return function(*args, **kwargs)
        return localized


def install_chinese(viewer):
    ui = viewer.gui.ui
    candidates = ['/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                  'C:/Windows/Fonts/msyh.ttc', '/System/Library/Fonts/PingFang.ttc']
    font_path = next((p for p in candidates if Path(p).is_file()), None)
    if font_path is None:
        raise RuntimeError('中文界面需要中文字体，请安装 Noto Sans CJK 字体')
    ui.io.font_default = ui.io.fonts.add_font_from_file_ttf(font_path, 16.0 * ui.dpi_scale)
    ui.imgui = ChineseImGui(ui.imgui)
