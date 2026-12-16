# 屏幕模拟预览

依据当前car_screen.c的四页布局更新，另包含彩条自检页。
所有摄像头图案、计数和IMU读数均为人工构造，不是实物采集。
使用替代等宽字体，实际逐飞8×16字形可能不同。不代表算法或硬件已验证。
测速页按停车状态显示0速度、0PWM，累计计数仅为示例。
参数页数值参考当前配置；以后修改配置后需重新同步预览脚本。

- four-pages-overview.png：四页总览
- camera-preview.png：摄像头
- speed-preview.png：测速
- parameters-preview.png：参数
- imu-preview.png：IMU
- self-test.png：默认自检

带320x240后缀的是原始尺寸，其余单页为3倍放大。
