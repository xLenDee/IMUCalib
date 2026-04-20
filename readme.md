# IMUCalibManager

IMUCalibManager 是一个轻量级 C++ IMU 校准库，支持加速度计六面校准、水平面倾斜校准以及陀螺仪开机静止零偏校准。

## 核心功能

1. 六面校准 (最小二乘法椭球拟合)：计算加速度计 3 轴缩放因子与零偏。
2. 水平校准：计算 IMU 安装倾斜角，生成对齐旋转矩阵。
3. 陀螺仪静止校准：开机自动检测绝对静止状态，消除陀螺仪零漂。
4. 实时修正：支持将陀螺仪数据同步旋转至物理水平面。
5. 自动存储：校准参数自动存入 imu_accel_matrix.ini。

## 快速使用

// 1. 初始化
IMUCalibManager calib;
calib.startThread();

// 2. 传入数据 (放入高频读取循环中)
IMUDataPoint data = {timestamp, RTVector3(gx,gy,gz), RTVector3(ax,ay,az)};
calib.pushData(data);

// 3. 触发校准 (按需调用)
calib.startAccelCalib();       // 六面校准
calib.startLevelCalib();       // 水平校准
calib.startStaticGyroCalib();  // 陀螺仪静止校准

// 4. 读取并应用参数
Matrix3x3 aMat, gRot;
Vector3 aBias, gBias;
if (calib.loadFinalMatrixFromFile("imu_accel_matrix.ini", aMat, aBias, gRot, gBias)) {
    RTVector3 outAccel, outGyro;
    IMUCalibManager::applyIMUCalibration(rawA, rawG, aMat, aBias, gRot, gBias, outAccel, outGyro);
}