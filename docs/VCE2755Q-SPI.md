# VCE2755Q 四线 SPI 验证笔记

板上 VCE2755Q 采用 3.3 V 供电，编码器 H2 为四线 SPI 接口。H2 的 1–6 脚依次为 GND、MOSI、CSN、SCK、MISO、3.3 V。[JF-VCE2755 编码器板原理图](../../../../JF-探索者电机开发套件/JF-探索者开发套件原理图/JF-VCE2755磁编码器板V1.0%28白色%29.pdf)

## 传输

- SPI 使用 Mode 3、MSB 先发。片选低有效，SCLK 空闲为高，在上升沿采样。CSN 建立时间至少 100 ns，保持时间至少半个 SCLK 周期。SCLK 周期至少 60 ns，高、低电平各至少 30 ns。5.3125 MHz 时 32 个时钟周期约 6.02 µs。系统上电时间表列 16 ms。[SG Micro 数据手册，第 5、16 页](https://www.sg-micro.com/rect/assets/db119b16-8eeb-40df-8fd5-74e92fd603fd/VCE2755.pdf#page=16)
- 在一次 CSN 低电平期间发送 `80 00` 读 ID，第二个接收字节为 `0x00` 寄存器值。QFN 封装的出厂默认值为 `0x5B`，SOIC-8 的默认值为 `0x5A`。该寄存器可写，地址字节的最高位为读写位，旧测试发出的 `00 00` 符合向 ID 寄存器写 0 的帧格式。仅凭一次读回 0 无法确定寄存器更改或持久化的原因。[SG Micro 数据手册，第 17、22 页](https://www.sg-micro.com/rect/assets/db119b16-8eeb-40df-8fd5-74e92fd603fd/VCE2755.pdf#page=22)
- 在一次 CSN 低电平期间发送 `83 00 00 00` 读取完整角度帧。接收的首字节对应指令阶段，后三字节依次为寄存器 `0x03`、`0x04`、`0x05`。记为 `a/b/c`，则 `angle18 = (a << 10) | (b << 2) | (c >> 6)`，机械角度为 `angle18 × 360 / 262144`。手册标定有效位数为 14 位，输出仍传送 18 位，因此只读前两个数据字节时，所得高 16 位中的低两位可以变化。[SG Micro 数据手册，第 18、19、22 页](https://www.sg-micro.com/rect/assets/db119b16-8eeb-40df-8fd5-74e92fd603fd/VCE2755.pdf#page=18)
- `c` 的 bit 5 为弱磁场标志 SMF，bit 4 为 BTE，低四位为 CRC。CRC 的 20 位输入为 `(a << 12) | (b << 4) | (c >> 4)`，按最高位先处理。多项式为 `x^4 + x + 1`，初值 0，无反射。实现时每位令 `feedback = ((crc >> 3) ^ next_bit) & 1`，再将 `crc` 左移并保留低四位，反馈为 1 时异或 `0x3`。[SG Micro 数据手册，第 22 页](https://www.sg-micro.com/rect/assets/db119b16-8eeb-40df-8fd5-74e92fd603fd/VCE2755.pdf#page=22)

## 板上通信判据

只使用读命令。通过 32 个时钟读取完整帧，连续核对 CRC、超时、漏帧与弱磁场标志，再通过手转检查角度变化和跨零回绕。ID 应单独记为出厂默认值或实际读回值。MCU 的 SWD 复位不会切断编码器供电，复核上电 ID 时需要真正断电再上电。

