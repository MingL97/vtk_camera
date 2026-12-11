#pragma once

namespace rgbd {

// iOS 风格主题：浅色（灰底白卡）/ 深色（系统黑灰）双调色板。
// 必须在 QApplication 构造后调用。
void applyIosTheme(bool dark);
// Win10/11 注册表 AppsUseLightTheme==0 → 深色
bool systemPrefersDark();

}  // namespace rgbd
