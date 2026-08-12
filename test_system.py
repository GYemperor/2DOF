"""
单元测试：底层PWM控制器模块测试
用于验证系统各模块的独立功能
"""

import sys
import unittest
from io import StringIO

# 导入待测模块
from dof_pwm import PurePythonPWMController
from kinematics import GimbalKinematics


class TestPWMController(unittest.TestCase):
    """PWM控制器单元测试"""
    
    def setUp(self):
        """测试前初始化"""
        self.controller = PurePythonPWMController()
    
    def test_angle_to_pwm_at_0_degrees(self):
        """测试0度角的PWM转换"""
        result = self.controller.angle_to_pwm_commands(0)
        self.assertAlmostEqual(result['pulse_width_ms'], 0.5, places=2)
        self.assertEqual(result['pulse_width_us'], 500)
    
    def test_angle_to_pwm_at_90_degrees(self):
        """测试90度角的PWM转换（中点）"""
        result = self.controller.angle_to_pwm_commands(90)
        self.assertAlmostEqual(result['pulse_width_ms'], 1.5, places=2)
        self.assertEqual(result['pulse_width_us'], 1500)
    
    def test_angle_to_pwm_at_180_degrees(self):
        """测试180度角的PWM转换"""
        result = self.controller.angle_to_pwm_commands(180)
        self.assertAlmostEqual(result['pulse_width_ms'], 2.5, places=2)
        self.assertEqual(result['pulse_width_us'], 2500)
    
    def test_protocol_parsing_valid(self):
        """测试有效协议帧解析"""
        result = self.controller.decode_and_execute("$CMD,90,90\n")
        self.assertIsNotNone(result)
        self.assertIn('pan', result)
        self.assertIn('tilt', result)
    
    def test_protocol_parsing_boundary(self):
        """测试边界值协议帧解析"""
        result = self.controller.decode_and_execute("$CMD,0,180\n")
        self.assertIsNotNone(result)
    
    def test_protocol_parsing_with_overflow(self):
        """测试越界保护"""
        result = self.controller.decode_and_execute("$CMD,250,300\n")
        self.assertIsNotNone(result)
        # 应该被限幅至180度以内
    
    def test_protocol_parsing_invalid(self):
        """测试非法协议帧拒绝"""
        result = self.controller.decode_and_execute("INVALID_DATA")
        self.assertIsNone(result)
    
    def test_protocol_parsing_garbage(self):
        """测试垃圾数据拒绝"""
        result = self.controller.decode_and_execute("some random text\n")
        self.assertIsNone(result)


class TestGimbalKinematics(unittest.TestCase):
    """运动学计算单元测试"""
    
    def setUp(self):
        """测试前初始化"""
        self.kinematics = GimbalKinematics(sphere_radius=4.0)
    
    def test_angle_conversion_center(self):
        """测试球心附近坐标转换"""
        # 正前方平视
        pan, tilt = self.kinematics.convert_coords_to_angles(x=4.0, y=0.0, z=0.0)
        self.assertEqual(pan, 0)
        self.assertEqual(tilt, 90)
    
    def test_angle_conversion_upward(self):
        """测试向上看的坐标转换"""
        pan, tilt = self.kinematics.convert_coords_to_angles(x=0.0, y=0.0, z=4.0)
        self.assertEqual(tilt, 180)  # 应该是最大仰角
    
    def test_angle_conversion_bounds(self):
        """测试输出角度是否在有效范围内"""
        for x in [0, 1, 2, 3, 4]:
            for z in [0, 1, 2, 3, 4]:
                pan, tilt = self.kinematics.convert_coords_to_angles(x, 0, z)
                self.assertGreaterEqual(pan, 0)
                self.assertLessEqual(pan, 180)
                self.assertGreaterEqual(tilt, 0)
                self.assertLessEqual(tilt, 180)


def run_tests():
    """运行所有测试"""
    print("\n" + "="*60)
    print("启动系统单元测试")
    print("="*60 + "\n")
    
    # 创建测试套件
    loader = unittest.TestLoader()
    suite = unittest.TestSuite()
    
    # 添加所有测试用例
    suite.addTests(loader.loadTestsFromTestCase(TestPWMController))
    suite.addTests(loader.loadTestsFromTestCase(TestGimbalKinematics))
    
    # 运行测试
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    
    # 输出测试总结
    print("\n" + "="*60)
    print(f"测试完成: {result.testsRun} 个用例")
    print(f"成功: {result.testsRun - len(result.failures) - len(result.errors)}")
    print(f"失败: {len(result.failures)}")
    print(f"错误: {len(result.errors)}")
    print("="*60 + "\n")
    
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(run_tests())
