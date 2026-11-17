/**
 * @file alg_rotation_matrix.h
 * @brief 旋转矩阵、IMU 姿态及云台编码器数据的定义与运算接口。
 * @author YLING
 * @date 2026/11/15
 *
 * 提供二维和三维旋转、矩阵乘法与转置、向量叉乘及底盘和云台姿态转换接口。
 * 角度使用 rad；返回的动态矩阵由调用方通过 Free_Matrix 释放。
 */


#ifndef ALL_DIRECTIONAL_WHEEL_CHASSIS_ROTATION_MATRIX_H
#define ALL_DIRECTIONAL_WHEEL_CHASSIS_ROTATION_MATRIX_H


//IMU物理量数据结构体
typedef struct
{
    //加速度计数据
    float Accel_X;
    float Accel_Y;
    float Accel_Z;
    //陀螺仪数据
    float Gyro_X;
    float Gyro_Y;
    float Gyro_Z;
    //欧拉角数据
    float Roll;
    float Pitch;
    float Yaw;

    float temperature;
} Struct_IMU_Data;

/**
 * @brief 云台电机编码器数据结构体
 */
typedef struct
{
    //Yaw 关节相对底盘的机械角,需要处理编码器零偏、电机方向和减速比，不能直接用云台 IMU 的 Yaw 姿态角代替
    float Yaw;
    //Pitch 关节相对 Yaw 机构的机械角,需要处理编码器零偏、电机方向和减速比，不能直接用云台 IMU 的 Pitch 姿态角代替
    float Pitch;
    // float Roll; // RM机器人云台一般没有Roll轴，如果有请取消注释
} Struct_Gimbal_Encoder_Data;

// 定义矩阵结构体
typedef struct
{
    int rows;
    int columns;
    float *data; // 使用一维数组存储连续数据
} Struct_Matrix;

Struct_Matrix Create_Matrix(int rows, int cols);
void Free_Matrix(Struct_Matrix *matrix);

Struct_Matrix Calculate_2D_Rotation_Matrix(float alpha);
Struct_Matrix Calculate_3D_Yaw_Matrix(float alpha);
Struct_Matrix Calculate_3D_Pitch_Matrix(float beta);
Struct_Matrix Calculate_3D_Roll_Matrix(float theta);

Struct_Matrix Calculate_Extrinsic_Rotation_Matrix(float alpha, float beta, float theta);
Struct_Matrix Calculate_Intrinsic_Rotation_Matrix(float alpha, float beta, float theta);

Struct_Matrix Get_Chassis_Rotation_Matrix(Struct_IMU_Data* imu_data);
float Get_Slope_Pitch(Struct_IMU_Data* imu_data);
float Get_Slope_Yaw(Struct_IMU_Data* imu_data);
float Get_Chassis_Yaw_Relative_To_Slope(Struct_IMU_Data* imu_data);

Struct_Matrix Multiply_Matrix(Struct_Matrix A, Struct_Matrix B);
Struct_Matrix Get_Gimbal_Rotation_Matrix(Struct_IMU_Data* imu_data, Struct_Gimbal_Encoder_Data* encoder_data);

Struct_Matrix Helper_Transpose_Matrix(Struct_Matrix mat);
Struct_Matrix Helper_Cross_Product(Struct_Matrix a, Struct_Matrix b);

#endif //ALL_DIRECTIONAL_WHEEL_CHASSIS_ROTATION_MATRIX_H
