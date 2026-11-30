#!/usr/bin/env python3
# coding=utf-8
"""
Description  : Example:支持从自动下载力估计模型权重到本地目录
"""
import os
from pyvitaisdk import VTSensor, VTSDeviceFinder, VTSError


def download_force_model():
    vtsensor = None
    try:
        finder = VTSDeviceFinder()
        if len(finder.get_sns()) == 0:
            print("No device found.")
            return
        sn = finder.get_sns()[0]
        print(f"sn: {sn}")
        config = finder.get_device_by_sn(sn)
        vtsensor = VTSensor(config=config)

        # 按本机 SN 从腾讯云下载力估计模型权重到 ./force_models/<SN>/
        # 目录内包含 <SN>.onnx.enc / <SN>.rknn.enc / <SN>.trt.enc
        # 及 normalization_params.json / calibration_params.json
        model_dir = vtsensor.download_force_model(dest_dir="./force_models")
        print(f"model dir: {model_dir}")
        for name in sorted(os.listdir(model_dir)):
            print(f"  {name}")

        # 注意：VTSensor 的 force_model_path 参数要传具体的模型文件路径，
        # 而不是上面的目录，例如：
        # force_model_path = os.path.join(model_dir, f"{sn}.onnx.enc")
        # vtsensor = VTSensor(config=config, force_model_path=force_model_path)
    except VTSError as e:
        print(f"Error: {e}, suggestion: {e.suggestion}")
    finally:
        if vtsensor is not None:
            vtsensor.release()


if __name__ == "__main__":

    download_force_model()
