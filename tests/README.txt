模块2测试
CTest 31项：模块1的3项状态检查＋模块2的28项检查。
新增test_input.cpp直接调用C++精确数值、网格和读取器。fixtures/decimal_oracle.tsv含200组Python Decimal 500位精度生成的加减乘/比较真值，随机种子2702；C++逐行检验。
verify_reference_inputs.py仅用于启动编译后的C++程序检查原工程Input下26个JSON，并独立比较epsilon/ExpandLimit、保存SHA256与报告；它不是输入实现或规划器依赖。用工作环境Python可运行。
本模块测试不证明后续碰撞谓词或SSS正确。
