#!/usr/bin/env python3
"""X3 PLUS 底盘驱动 + /RGBColor 纯色话题。

继承原厂 yahboomcar_driver（不修改原厂源码），仅新增订阅 /RGBColor(std_msgs/ColorRGBA)。
本节点会独占 /dev/myserial，运行时须关闭原厂 Mcnamu_driver_X3。
原厂 /RGBLight 特效、/Buzzer、/cmd_vel、/voltage 等接口全部保留。
"""

import rclpy
from std_msgs.msg import ColorRGBA

from yahboomcar_bringup.Mcnamu_driver_X3 import yahboomcar_driver

from status_indicator.color_utils import ALL_LEDS, rgba_to_rgb255


class ColorDriver(yahboomcar_driver):
    def __init__(self, name):
        super().__init__(name)
        self.sub_rgb_color = self.create_subscription(
            ColorRGBA, 'RGBColor', self.rgb_color_callback, 10)
        self.get_logger().info('color_driver ready: /RGBColor (ColorRGBA r,g,b,a in 0..1)')

    def rgb_color_callback(self, msg):
        r, g, b = rgba_to_rgb255(msg.r, msg.g, msg.b, msg.a)
        # 与原厂回调一致，重复发送 3 次抵抗串口丢帧
        for _ in range(3):
            self.car.set_colorful_lamps(ALL_LEDS, r, g, b)


def main(args=None):
    rclpy.init(args=args)
    driver = ColorDriver('driver_node')
    try:
        rclpy.spin(driver)
    except KeyboardInterrupt:
        pass
    finally:
        driver.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
