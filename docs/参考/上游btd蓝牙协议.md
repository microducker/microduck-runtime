> **参考资料，当前固件没有用它。** 这是上游 btd/configd（官方 App 用的协议）的整理，留作以后需要兼容官方协议时参考。我们手机 App 用的协议是 [../蓝牙协议.md](../蓝牙协议.md)。

# MicroDuck 蓝牙（BLE）协议 —— 手机 App 开发者文档

> 面向：从零实现 iOS / Android 客户端、但看不到 Rust 源码的开发者。
> 依据：`firmware/build/src` 下的上游源码（只读），API 版本 `API_VERSION = 69`（proto:687）。
> 机器人上实际跑的版本可能不同，连接后以 GATT 读出的版本号和 `hello` 的回答为准。

## 0. 约定

**引用格式。** 每个 UUID、字节偏移、字段名、方法名、数字后面都标了出处，路径都相对于
`microduck-runtime/firmware/build/src/`。为了不让正文太长，两个最常用的文件用缩写：

| 缩写 | 实际路径 |
|---|---|
| `proto:N` | `duck-ipc-proto/src/lib.rs` 第 N 行 |
| `route:N` | `btd/src/route.rs` 第 N 行 |

其余写全路径，例如 `（duck-ble/src/gatt.rs:26）`。

**「待确认」** 表示源码里没找到确定答案、文档和代码互相矛盾，或者要在我们自己的机器上实测。
全文的待确认项汇总在 §10。

**「建议」** 表示这是给 App 的实现建议，不是协议规定。

**JSON 字段名。** 除非特别说明，所有字段名都是 Rust 字段名原样（snake_case，例如
`attempts_remaining`），协议类型里**没有** camelCase 重命名。枚举值统一是 snake_case 字符串
（例如 `"wpa_psk"`、`"bad_key"`）。所有参数结构体都带 `deny_unknown_fields`：
**多发一个未知字段会直接得到 `-32602 INVALID_PARAMS`**（proto:64-70 的说明）。

---

## 1. 概览

### 1.1 架构（文字版）

```
 手机 App
   │  BLE：1 个 GATT 服务，1 个特征（读 / 写 / 通知）
   ▼
 btd（BLE 传输适配器，非特权进程，不持有任何业务状态）
   │  · 分包重组（按换行切分的 NDJSON）
   │  · PIN 门禁（system.authenticate，由 btd 自己回答）
   │  · 白名单路由（route.rs：只放行一部分方法）
   │  · 原样转发请求行，不改 id、不改 params
   ├──unix socket──▶ configd   （wifi、名字、重启、日志、手柄配对）
   ├──unix socket──▶ robotd    （机器人控制：起立、技能、声音、灯……）
   ├──unix socket──▶ updaterd  （hello、软件/系统更新、策略下载、账号）
   └──unix socket──▶ nfcd      （NFC 标签读写、拍照、相册）
```

出处：btd 只连 Updater / Robot / Config / Nfc 四个服务（route:34-43）；请求原样转发、
不改 id（btd/src/session.rs:7-11）；`system.authenticate` 由 btd 本地回答（route:67-70、route:601-609）。

### 1.2 三条基本事实

1. **一个特征承担全部收发**：写请求、订阅通知收回答，都在同一个特征上（duck-ble/src/gatt.rs:12-20）。
2. **线上格式是 JSON-RPC 2.0，每行一个对象（NDJSON）**。BLE 层没有长度头，**换行符 `0x0A` 就是帧界**（duck-ble/src/framing.rs:9-16）。
3. **同一时间只服务一台手机**。有手机连着时，机器人改为不可连接的广播（btd/src/bluez.rs:818-841）。

---

## 2. 发现（扫描与广播）

### 2.1 机器人叫什么名字

广播里的 Local Name 就是 configd 存的机器人名字（btd/src/bluez.rs:322-333、896）：

| 情况 | 名字 | 出处 |
|---|---|---|
| 用户改过名（`system.setName`） | 用户设定的名字，清洗后最多 24 个字符 | configd/src/store.rs:26、203-219 |
| 没改过名、能读到 SoC 序列号 | `duck-` + SHA-256(序列号) 前 2 个字节的小写十六进制，例如 `duck-c51b` | robotd-params/src/serial.rs:38、59-62；configd/src/identity.rs:95 |
| configd 不应答 | 机器人的 `/etc/hostname`，读不到则 `robot` | btd/src/main.rs:71-79、116-121 |
| btd 启动时带了 `--name` | 固定名字（仅调试用） | btd/src/main.rs:62-68 |

- 改名后约 5 秒内广播会更新（btd 每 5 s 问一次 configd，btd/src/bluez.rs:166）。
- btd 同时把 BlueZ 适配器的 Alias（GAP Device Name，`0x2A00`）设成同一个名字，所以系统蓝牙设置里看到的名字也一致（btd/src/bluez.rs:790-812、874-879）。
- 默认名只有 65536 种，**不保证唯一**（robotd-params/src/serial.rs:56-58）。App 应该用 `system.info` 返回的 `serial` 作为机器人的长期身份（docs/design/app-path-design.md §8.2「What the app should do」）。

### 2.2 广播内容（逐字节）

btd 注册的广播（btd/src/bluez.rs:881-900）：

| AD 项 | 内容 | 出处 |
|---|---|---|
| Flags | 由 BlueZ 生成；只有可连接时才置 general-discoverable | btd/src/bluez.rs:891-895 |
| 128 位服务 UUID 列表 | `6f5d2a10-3b47-4c8e-9a1f-2d7e8c4b6019` | duck-ble/src/gatt.rs:26；btd/src/bluez.rs:882 |
| Manufacturer Specific Data | 公司 ID `0xFFFF` + IPv4 地址负载，见下表 | duck-ble/src/adv.rs:53；btd/src/bluez.rs:883-885 |
| Local Name | 机器人名字（见 §2.1） | btd/src/bluez.rs:896 |
| Service Data | **没有**（源码里没有设置 service_data） | btd/src/bluez.rs:881-900 |

预算：旧式（legacy）广播共 31 字节，Flags 占 3，128 位 UUID 占 2+16，厂商数据头 2 + 公司 ID 2，
剩下的地址负载 4 字节；名字放在扫描响应（scan response）里，不占这 31 字节（duck-ble/src/adv.rs:16-21）。
**「待确认」**：configd/src/store.rs:20-25 的注释说名字和 flags、UUID 共用 31 字节，跟 adv.rs:21
「BlueZ 把 Local Name 放进扫描响应」的说法不一致。App 一律用主动扫描（active scan）读名字，就不受影响。

**厂商数据负载**（公司 ID 之后的字节）：

| 偏移 | 长度 | 含义 | 出处 |
|---|---|---|---|
| 0 | 1 | IPv4 第 1 段（网络字节序，即 `192.168.1.42` 的 `192`） | duck-ble/src/adv.rs:78-80（`Ipv4Addr::octets()`） |
| 1 | 1 | IPv4 第 2 段 | 同上 |
| 2 | 1 | IPv4 第 3 段 | 同上 |
| 3 | 1 | IPv4 第 4 段 | 同上 |
| 4 | 1 | 可选标记：`0x01` = 扩展广播双胞胎，`0x02` = 忙（不可连接） | duck-ble/src/adv.rs:56-57 |

- 没连 wifi 时发 `0.0.0.0`，而不是省掉这个字段：字段缺失表示旧固件，字段为 0 表示没有地址（duck-ble/src/adv.rs:26-31、74-80）。
- 只有长度为 4，或者长度为 5 且最后一字节是 `0x01`/`0x02` 时才是地址；其它长度一律不当地址解（duck-ble/src/adv.rs:90-95、179-193）。
- 如果 BlueZ 拒绝带地址的广播，btd 会退回到**不带厂商数据**的广播（btd/src/bluez.rs:908-918）。
- 平台差异（平台通用知识，非源码）：iOS 的 `CBAdvertisementDataManufacturerDataKey` 给出的字节**包含**开头 2 字节公司 ID（`FF FF a b c d [mark]`）；Android 的 `ScanRecord.getManufacturerSpecificData(0xFFFF)` 返回的字节**不含**公司 ID。

**同时存在的几种广播**：

| 机器人状态 | 广播 | 负载 | 出处 |
|---|---|---|---|
| 空闲 | 旧式广播，可连接（`Type::Peripheral`） | 4 字节地址 | btd/src/bluez.rs:886-887、903-904 |
| 空闲 | 扩展广播双胞胎，可连接，次信道 1M | 4 字节地址 + `0x01` | btd/src/bluez.rs:921-926；duck-ble/src/adv.rs:83-87 |
| 有手机连着 | 旧式广播，**不可连接**（`Type::Broadcast`），没有扩展双胞胎 | 4 字节地址 + `0x02` | btd/src/bluez.rs:888-890、905-906、921 |

- 扩展双胞胎是给 Linux 笔记本（Intel 网卡，CSA #2 问题）用的（docs/design/app-path-design.md §3.8）。两条广播来自不同的随机地址，扫描器会看到「两台同名设备」。**App 应以 4 字节（不带标记）那条为主**，或按「名字 + 地址」把两条合并成一台机器人。手机能否看到/经由扩展广播连接，**「待确认」**（app-path-design.md §3.8 末段写明尚未验证）。
- 忙状态的广播用不可解析的私有地址，和空闲时的外设地址不同，只能按名字和服务 UUID 认（app-path-design.md §3.7 末段）。
- 机器人参加「合唱」时会额外发一条信标广播，同样用公司 ID `0xFFFF`，但**不带服务 UUID、也不带名字**（btd/src/chorale.rs:144-161）。所以不能只凭公司 ID `0xFFFF` 认机器人。

广播间隔 100–150 ms（btd/src/bluez.rs:110-111）。

### 2.3 扫描注意事项（实测结论）

1. **不要用服务 UUID 过滤扫描**（尤其 iOS）。CoreBluetooth 严格执行过滤，而已绑定的外设经常发服务列表为空的广播，过滤后这台机器人会**完全不出现**（app-path-design.md §3.3）。正确做法：不过滤扫描，自己按「服务 UUID → 已知名字 / 已存的外设标识 → 连上后确认有我们的特征」逐级判断。
2. **轮询直到出现候选**，不要「睡几秒拍一次快照」（app-path-design.md §3.3 末段）。参考：duckctl 扫 8 s、每 250 ms 看一次（duckctl/src/main.rs:68、85）。
3. iOS 首次连接成功后保存外设 identifier，下次用 `retrievePeripherals(withIdentifiers:)` 直连，可以跳过扫描（app-path-design.md §3.3、§3.4）。但蓝牙地址可能变（同一块板子 16 次开机出现过两个地址，app-path-design.md §8.6），地址一变 identifier 就失效，所以长期身份仍用 `serial`。
4. RSSI 只能用来排序，不能当身份（app-path-design.md §8.2）。
5. **断开后要等一会儿再连**：会话结束后 btd 会整体重新注册（btd/src/bluez.rs:655-660），然后等 `ADAPTER_RETRY = 5 s` 才重新广播（btd/src/bluez.rs:133、228-236）。建议：断开后至少等 5–10 s 再扫描、重连。
6. 机器人开机后蓝牙适配器大约 73 s 才出现（btd/systemd/btd.service:23-26）；这段时间扫不到是正常的。
7. 广播里的 IPv4 可以直接用来显示「机器人在哪个地址」，不用连接（duck-ble/src/adv.rs:8-14）。

---

## 3. GATT

### 3.1 服务与特征

| 项 | UUID | 出处 |
|---|---|---|
| 主服务 | `6f5d2a10-3b47-4c8e-9a1f-2d7e8c4b6019` | duck-ble/src/gatt.rs:26；btd/src/bluez.rs:396-399 |
| RPC 特征（唯一的特征） | `6f5d2a11-3b47-4c8e-9a1f-2d7e8c4b6019` | duck-ble/src/gatt.rs:39；btd/src/bluez.rs:400-401 |

### 3.2 特征属性

| 操作 | 支持 | 是否要求加密 | 说明 | 出处 |
|---|---|---|---|---|
| Read | 是 | 是（`encrypt_read`，在要求配对时） | 返回 **1 个字节**：`API_VERSION as u8`，当前为 69（`0x45`） | btd/src/bluez.rs:415-424；proto:687 |
| Write（带响应） | 是 | 是（`encrypt_write`，在要求配对时） | 写请求字节 | btd/src/bluez.rs:426-432 |
| Write Without Response | 是 | 同上 | 同上 | btd/src/bluez.rs:431 |
| Notify | 是 | 否（Notify 没有加密标志） | 回答和服务器推送 | btd/src/bluez.rs:509-510、403-406 |

「要求配对」默认是开的：`require_pairing = --require-pairing || !--insecure-no-pairing`（btd/src/main.rs:123），
只有显式带 `--insecure-no-pairing`（隐藏参数，仅限隔离的开发台）才关（btd/src/main.rs:48-50）。
**「待确认」**：route:158-172 的注释和 app-path-design.md §5.5 正文都说「默认不加密」，与 main.rs:123
和 app-path-design.md 顶部的「Security update」矛盾；以 main.rs 为准，但我们自己机器的 systemd
drop-in 有没有加 `--insecure-no-pairing` 要上机确认（btd 每次启动会打 warn
「serving WITHOUT pairing」，btd/src/main.rs:153-160）。

**这次「读」是协议的一部分，不是可选的**：订阅不需要加密，所以如果不先读，客户端会订阅成功、
第一次写被静默拒绝，macOS 上既不弹配对框也不报错。读一个要求加密的特征会得到
「Insufficient Authentication/Encryption」，手机系统因此当场发起配对（duck-ble/src/gatt.rs:34-38；
duckctl/src/main.rs:2082-2091）。

版本号**只用来提示，不用来拒绝**：版本不同大多数调用仍然能用，方法不存在会得到 `-32601`、参数变了会得到
`-32602`（app-path-design.md §3 第二段）。（官方 App 自己选择拒绝 API < 31 的机器人，mobile-app.md §6；这是它的取舍，不是协议要求。）

### 3.3 MTU 与通知负载大小

- 机器人每条通知的负载 = `clamp(ATT_MTU − 3, 20, 512)`（duck-ble/src/framing.rs:69-75）。
  - 512 是特征值长度上限（Core 规范），MTU 517 时 `517−3=514` 会超出，iOS 会**静默丢掉后 2 字节**，所以要再夹到 512（duck-ble/src/framing.rs:48-68）。
  - iPhone 实测 ATT MTU 515，对应通知负载 512（app-path-design.md §3.6 末段）。
- **机器人只能从「手机写过来的请求」里得知 MTU**（BlueZ 只在写请求上报告 MTU）。一个新会话从 20 字节起步（duck-ble/src/framing.rs:43-46；btd/src/bluez.rs:520-524），收到第一次写之后才按真实 MTU 切分回答（btd/src/bluez.rs:449-453；btd/src/link.rs:42-51）。所以第一条回答之前一定已经有一次写（通常就是 `system.authenticate`）。
- 一行回答在切分时只读一次 MTU，同一行不会用两种大小切（btd/src/session.rs:307-317）。
- 机器人每发 16 条通知暂停 20 ms（btd/src/bluez.rs:70、73），这是它唯一的流控。

### 3.4 分包与重组（逐字节）

**没有帧头。** 规则只有一句：**把一行 JSON（UTF-8）后面加一个 `0x0A`，按负载大小切成若干段，按顺序发；
接收方把所有段拼起来，遇到 `0x0A` 就切出一行。**（duck-ble/src/framing.rs:9-16、176-190）

为什么安全：`serde_json` 会把字符串里的换行转义成 `\n`，序列化后的 JSON 对象里不会出现裸 `0x0A`
（duck-ble/src/framing.rs:10-12）。App 自己序列化 JSON 时也必须保证这一点（标准 JSON 库都会转义）。

**发送（手机 → 机器人）：**

| 规则 | 出处 |
|---|---|
| 行尾必须有且只有一个 `\n`；换行属于最后一段，不单独发 | duck-ble/src/framing.rs:176-190、297-306 |
| 每段不超过可写长度（iOS：`maximumWriteValueLength(for:)`；Android：`MTU − 3`）。20 字节在任何链路上都安全 | duck-ble/src/framing.rs:43-46；duckctl/src/main.rs:2632-2635 |
| **一行请求最长 8192 字节**（含换行前的内容）。超过后机器人清空缓冲并**断开会话**，不回任何错误 | duck-ble/src/framing.rs:18-27、140-146；btd/src/session.rs:57-66 |
| 必须是合法 UTF-8，否则断开会话 | duck-ble/src/framing.rs:159-165 |
| 段必须按顺序到达。机器人单线程处理以保证顺序（btd/src/main.rs:81-97），手机侧也要**串行写**：等上一段写完（带响应写的回调 / iOS `peripheralIsReady(toSendWriteWithoutResponse:)` / Android `onCharacteristicWrite`）再写下一段 | btd/src/link.rs:19-33 |
| 必须**先订阅通知再写**；没有订阅时写会被以 ATT 错误拒绝 | btd/src/bluez.rs:457-466 |
| 机器人入口队列 512 段（btd/src/link.rs:33），队列满时写会被 ATT 错误拒绝（可重发），不会丢段 | btd/src/bluez.rs:468-479 |
| 允许一次写里带多行（例如把两个短请求拼在一起） | duck-ble/src/framing.rs:135-139 |
| 空行和 `\r\n` 都被容忍（空行跳过） | duck-ble/src/framing.rs:152-158 |

**带不带响应写？** 建议：`system.authenticate`（会话第一次写）用**带响应写**，因为不带响应的写在被拒绝
（例如加密不足）时什么也看不到，客户端只会傻等超时（duckctl/src/main.rs:2770-2779）。之后的请求可以用
不带响应写提速（duckctl/src/main.rs:2632-2645 就是这样做的）。

**接收（机器人 → 手机）：** 所有通知按到达顺序追加进缓冲区，每遇到一个 `0x0A` 就切出一行、去掉可选的 `\r`、
跳过空行。建议缓冲上限 64 KiB（`MAX_REPLY_LINE`，duck-ble/src/framing.rs:29-41），这是客户端的上限，
机器人发的单行回答（例如 `update.show`、`system.logs`）可能超过 8 KiB。

伪代码：

```text
// ---- 发送 ----
func sendLine(json: String):
    bytes = utf8(json)
    if bytes.last != 0x0A: bytes.append(0x0A)          // framing.rs:185-188
    assert bytes.count - 1 <= 8192                      // framing.rs:27
    chunk = max(20, maxWriteLength)                     // framing.rs:183
    for i in stride(0, bytes.count, chunk):
        await writeSerially(bytes[i ..< min(i+chunk, bytes.count)])

// ---- 接收 ----
var buf = Bytes()
func onNotify(value: Bytes):
    if buf.count + value.count > 65536: buf.clear(); error("line too long")   // framing.rs:41,141-146
    buf.append(value)
    while let k = buf.firstIndex(of: 0x0A):
        line = buf[0 ..< k]; buf.removeFirst(k + 1)
        if line.last == 0x0D: line.removeLast()          // framing.rs:153-154
        if line.isEmpty: continue                        // framing.rs:156-158
        handleLine(utf8Decode(line))
```

---

## 4. 连接流程

### 4.1 时序

```
1. 扫描（§2.3），找到候选
2. connect
3. discoverServices / discoverCharacteristics → 找到 6f5d2a10… / 6f5d2a11…
4. read(6f5d2a11…)          ← 触发系统配对（just-works），返回 1 字节 API 版本
5. 订阅 notify(6f5d2a11…)    ← 机器人在此刻创建会话（btd/src/bluez.rs:509-545）
6. （可选）hello              ← 允许在认证前调用
7. system.authenticate(PIN)  ← 在此之前除 hello 外一律拒绝
8. 正常调用
```

参考超时（duckctl 的取值）：连接 20 s、服务发现 20 s、首次读 15 s（duckctl/src/main.rs:150-152）。

### 4.2 配对

- 机器人注册的配对代理声明 `NoInputNoOutput`，即 **just-works 配对：链路加密，但不认证身份**（btd/src/agent.rs:1-10、11）。
- Android 有时仍会请求数字确认，机器人直接接受，**不比对数字**（btd/src/agent.rs:29-36）。手机上可能弹一个「配对请求」确认框，用户点同意即可。
- 机器人在要求配对时把适配器设为可配对（btd/src/bluez.rs:267-272），没有「配对窗口」，随时可配（btd/src/pairing.rs:39-52）。
- 如果用户在手机设置里「忘记」了机器人，重新配对需要机器人端 BlueZ 设置了 `JustWorksRepairing = always`，否则会报 `PIN or Key Missing (0x06)`（app-path-design.md §5.2）。我们的镜像是否设置了，**「待确认」**。
- iPhone 在「要求配对」开启时完整走通加密读的流程，上游文档写明**尚未验证**；Android 在 2026-11-08 的测试板上验证过（app-path-design.md §5.5 第一段）。**「待确认」**：在我们的机器上用 iPhone 实测。

### 4.3 PIN：从哪来、默认值

PIN 由 configd 保存，btd 在每次 `system.authenticate` 时现问 configd（不缓存，btd/src/session.rs:234-238；btd/src/pairing.rs:70-93）。取值顺序：

1. 用户在机器人上用 `robotctl system set-pin` 设过的 PIN（存在 configd 的 `config.json` 里，configd/src/store.rs:121-127）。**蓝牙上不能读、也不能改 PIN**（route:229）。
2. 否则，如果 ID EEPROM（`/sys/bus/i2c/devices/1-0050/eeprom`）开头是 18 位 ASCII 数字的标签序列号，默认 PIN = **序列号的最后 6 位**（configd/src/identity.rs:64-83；robotd-params/src/label.rs:23、26；configd/src/main.rs:284-299）。
3. 否则为出厂 PIN **`000000`**（configd/src/store.rs:37）。Radxa Zero 3W 没有这颗 EEPROM，所以是 `000000`（configd/src/identity.rs:37-39）。

规则：

- 恰好 6 位数字，**按字符串比较**，前导零有效：`000042` 和 `42` 不同（configd/src/store.rs:41-46、129-136；btd/src/session.rs:232-237、265-270）。
- App 内部一律把 PIN 当字符串处理，不要转成整数。
- 我们的机器人属于上面哪一种（是否有标签 EEPROM、是否改过 PIN），**「待确认」**。

### 4.4 `system.authenticate` 的表现

请求（proto:1279、proto:4434）：

```json
{"jsonrpc":"2.0","id":1,"method":"system.authenticate","params":{"pin":"000000"}}
```

| 情况 | 回答 | 出处 |
|---|---|---|
| PIN 正确 | `{"jsonrpc":"2.0","id":1,"result":{"authenticated":true,"attempts_remaining":3}}` | btd/src/session.rs:272-290；proto:4448-4455 |
| PIN 错误 | **不是 error**，而是 `result`：`{"authenticated":false,"attempts_remaining":2}` | btd/src/session.rs:293-304 |
| 第 3 次错误 | `{"authenticated":false,"attempts_remaining":0}`，发完后机器人**关闭会话** | btd/src/session.rs:29、300-304、80-83 |
| configd 不应答 | error `-32603`，消息 `cannot check the PIN: configd is not answering` | btd/src/session.rs:247-258 |
| 认证前调用别的方法（`hello` 除外） | error `14`（PERMISSION_DENIED），消息 `<method> needs authentication first: send system.authenticate …` | btd/src/session.rs:162-185 |

注意：

- 认证成功时 `attempts_remaining` 总是返回 3（常量），不是剩余次数（btd/src/session.rs:283-286）。
- 次数只在一个会话内计数；重连就重置（app-path-design.md §5.6）。
- **每次重连都要重新认证**：会话随订阅创建、随断开销毁，新会话一律未认证（app-path-design.md §3.2 末段）。
- 认证失败到 0 次后会话关闭，btd 随即重新注册 GATT（btd/src/bluez.rs:584-601、655-657），手机上的具体表现（断开 / 服务变更 / 通知停止）**「待确认」**。

### 4.5 `hello`（可选）

认证前也可以调用（btd/src/session.rs:162-171）。它由 **updaterd** 回答，不是 configd（proto:1884），所以 updaterd 没起来时会得到 `-32603 "Updater is not answering: …"`（btd/src/session.rs:214-227）。duckctl 根本不调用 hello，直接认证（duckctl/src/main.rs:2122-2140）。

```json
→ {"jsonrpc":"2.0","id":0,"method":"hello","params":{"api_version":69,"client":"duck-app"}}
← {"jsonrpc":"2.0","id":0,"result":{"api_version":69,"daemon_version":"0.14.2","revision":null}}
```

- params：`api_version`（u32，必填）、`client`（字符串，可选）（proto:2850-2855）。
- result：`api_version`、`daemon_version`（semver 字符串或 null）、`revision`（字符串或 null，始终出现）（proto:4504-4511；updater/src/ipc.rs:590-603）。
- 版本不同只记日志，不拒绝（updater/src/ipc.rs:591-593）。

### 4.6 安全模式（PSK，简述）

如果机器人有「设置码」（`ble-psk` 凭据：生产机写在 ID EEPROM，开发板手工安装），btd 启动时**自动**进入安全模式（btd/systemd/btd.service:42-44；btd/src/main.rs:52-60、126-152）：

- 先做 `Noise_NNpsk0_25519_ChaChaPoly_SHA256` 握手，帧类型 Start/Challenge/Confirm/Ready/Data（duck-auth/src/wire.rs:22-27；app-path-design.md §5.4「Proposed app authentication flow」第 2 条）。
- 15 s 内必须完成握手（btd/src/secure.rs:37），之后每条 JSON-RPC 行都封装在加密的 Data 帧里；**不接受明文**，也**不走 PIN**（btd/src/secure.rs:3、35）。60 s 没有请求即过期（btd/src/secure.rs:16-18）。
- 设置码格式 `md1:<duck-xxxx>:<64 位十六进制>`（docs/robot/authenticated-app-mvp.md「Prepare one robot」）。

本文其余部分描述的是 **PIN 模式**。我们的机器人是否带设置码（即是否会进安全模式），**「待确认」**；如果是，需要另写一份基于 `duck-auth` 的客户端说明。

---

## 5. 消息格式

### 5.1 请求

```json
{"jsonrpc":"2.0","id":7,"method":"net.status","params":{}}
```

| 字段 | 类型 | 说明 | 出处 |
|---|---|---|---|
| `jsonrpc` | 字符串 | 固定 `"2.0"` | proto:35、2578-2586 |
| `id` | 非负整数或字符串 | 省略 = 通知（不要回答） | proto:1432-1438、2580-2582 |
| `method` | 字符串 | 方法名 | proto:2583 |
| `params` | 对象 | 可省略；**建议总是发对象**，无参数的方法发 `{}` | proto:2584-2585 |

params 的规则（proto:2187-2332）：

- 无参数的方法**忽略**收到的 params（proto:2191）。
- 有参数的方法若**省略** params，会被当作 `null` 解析，通常得到 `-32602`（proto:2193-2196）。只有 `pad.pair`、`os.apply`、`os.switch`、`nfc.read`、`vetbook.share` 允许省略（proto:2231-2234、2266-2283、2300-2308）。
- 所以：**总是带 `"params":{...}`**。

**`id` 的选择（建议）：** 每个会话内用递增整数，且不要复用。btd 不改写 id（btd/src/session.rs:7-11），回答靠 id 配对。

**不带 id 的请求（通知）：**

- btd 会转发（认证后、且该方法被允许时），但**被拒绝的通知直接丢弃，不给任何回答**（btd/src/session.rs:148-160、206-212）。
- configd 和 updaterd **直接忽略**不带 id 的请求（configd/src/main.rs:458-460；updater/src/ipc.rs:549-551）。
- robotd 会执行连续意图（`robot.move` 等）但不回答（robotd/src/main.rs:5333-5349、5391-5442）。
- 结论：**只有 `robot.move`（以及将来其它连续意图）可以不带 id 发**，其余一律带 id。

### 5.2 回答

成功：

```json
{"jsonrpc":"2.0","id":7,"result":{ ... }}
```

失败：

```json
{"jsonrpc":"2.0","id":7,"error":{"code":-32602,"message":"unknown field `foo`, expected `ssid` or `psk`"}}
```

| 字段 | 说明 | 出处 |
|---|---|---|
| `id` | 对应请求的 id；请求本身解析失败时为 `null` | proto:2736-2744；btd/src/session.rs:138-147 |
| `result` | 成功时出现 | proto:2740-2741 |
| `error.code` | 整数，见 §5.4 | proto:2778-2784 |
| `error.message` | 可直接显示给用户的字符串 | proto:2780-2781 |
| `error.data` | 可选，目前基本不用 | proto:2782-2783 |

**很多「失败」是放在 `result` 里而不是 `error` 里的**，例如 `IntentResult {"accepted":false,"reason":"…"}`、
`ConnectResult {"outcome":"failed",…}`、`AuthenticateResult {"authenticated":false,…}`。逐个方法看 §6。

**回答顺序不保证**：btd 按「服务 × 通道（lane）」分别开连接，不同通道上的回答可能先后颠倒（app-path-design.md §3.5）。一律按 id 配对。

### 5.3 服务器推送（通知）

没有 `id`，有 `method` 和 `params`。经 BLE 能收到的只有一种：

```json
{"jsonrpc":"2.0","method":"update.progress","params":{"component":"daemon","phase":"downloading","percent":42,"detail":null}}
```

来自 `update.subscribe`（§6.5），`params` 结构见 `Progress`（proto:4567-4575；proto:894）。

### 5.4 错误码

| code | 名称 | 含义 / App 该怎么做 | 出处 |
|---|---|---|---|
| -32700 | PARSE_ERROR | 发来的行不是合法 JSON-RPC；`id` 为 null | proto:1385；btd/src/session.rs:138-147 |
| -32600 | INVALID_REQUEST | 请求结构不对 | proto:1386 |
| -32601 | METHOD_NOT_FOUND | 机器人不认识这个方法（版本更旧），消息 `unknown method "…"` | proto:1387、2325-2330 |
| -32602 | INVALID_PARAMS | 参数缺失、类型错、或有未知字段（消息会点名） | proto:1388、2193-2196 |
| -32603 | INTERNAL_ERROR | 内部错误；常见：`<服务> is not answering: …`（某个守护进程挂了） | proto:1389；btd/src/session.rs:214-227 |
| 1 | BUSY | 正在更新，稍后重试 | proto:1392 |
| 2 | UNKNOWN_COMPONENT | 没有这个组件 | proto:1393 |
| 3 | PROTOCOL_MISMATCH | 已废弃，只有 ≤0.5.1 的 updaterd 会发 | proto:1394-1400 |
| 4 | PREFLIGHT_FAILED | 更新预检失败 | proto:1401 |
| 5 | NETWORK | 网络错误 | proto:1402 |
| 6 | VERIFICATION_FAILED | 签名/哈希校验失败 | proto:1403 |
| 7 | INCOMPATIBLE | 不兼容 | proto:1404 |
| 8 | HOOK_FAILED | 安装钩子失败 | proto:1405 |
| 9 | HEALTH_CHECK_FAILED | 健康检查失败 | proto:1406 |
| 10 | ROLLBACK_FAILED | 更新失败且回滚也失败（最严重） | proto:1407-1409 |
| 11 | NOT_INSTALLED | 该版本没装 | proto:1410-1412 |
| 12 | WOULD_DOWNGRADE | 会降级 | proto:1413-1414 |
| 13 | ARCHIVE_TOO_LARGE | 包太大 | proto:1415-1416 |
| 14 | PERMISSION_DENIED | ① 未认证；② 该方法**蓝牙不允许**，消息 `<method> is not available over Bluetooth; use robotctl on the robot` | proto:1417-1419；btd/src/session.rs:162-185；route:611-624 |
| 15 | NOT_SUPPORTED | 板子不支持（例如没有 A/B 分区时的 `os.*`） | proto:1420-1423 |
| 16 | SESSIONS_CONNECTED | 有 WebRTC 用户连着，更新会断开他们；问用户后带 `interrupt_sessions: true` 重发 | proto:1424-1428 |

### 5.5 通道（lane）与超时

btd 对每个服务按「占用连接多久」分 4 条通道，各开一个连接；**同一服务同一通道上的请求排队串行执行**（app-path-design.md §3.5；proto:1688-1693）：

| 通道 | 典型耗时 | 建议客户端超时 |
|---|---|---|
| Prompt | 查询级，毫秒到秒 | 15 s（duckctl/src/main.rs:105） |
| Slow | 联网或扫描，秒级 | 60 s（duckctl/src/main.rs:106） |
| Operation | 长操作（net.connect 最长约 55 s、pad.pair 最长 120 s、更新数分钟） | 见各方法 |
| Stream | 永不回答（update.subscribe） | 无 |

- 上游守护进程如果关闭连接而不回答，btd **不会替它回错误**，手机只会等不到回答（btd/src/upstream.rs:1-9、113）。所以 **App 必须对每个请求自己设超时**。
- 更新期间两次进度之间最长可能沉默 600 s（proto:706-718），duckctl 用 660 s 的空闲超时（duckctl/src/main.rs:119-120）。

---

## 6. 方法参考

只列 route.rs 允许的方法，外加即将放开的 `robot.move`。每个方法标注：允许它的 route.rs 行、
方法名常量行、上游服务与通道（来自 `Call::destination`，proto:1878-2048）。

### 6.1 握手与认证

| 方法 | route | 常量 | 服务 / 通道 |
|---|---|---|---|
| `hello` | route:83 | proto:853 | updaterd / Prompt（proto:1884） |
| `system.authenticate` | route:87 | proto:1279 | btd 本地（route:603） |

详见 §4.4、§4.5。

### 6.2 网络配置（configd）

#### `net.status`
- route:156；proto:1256；configd / Prompt（proto:1989）
- 作用：wifi 当前状态；`net.connect` 进行中时带进度。
- params：`{}`
- result（`NetStatusResult`，proto:5565-5584）：

```json
{"state":"connected","ssid":"Home","signal":72,"ip4":"192.168.1.42","ip6":null,"mac":"aa:bb:cc:dd:ee:ff","iface":"wlan0"}
```

  - `state`：`connected` / `connecting` / `disconnected` / `unavailable`（proto:5550-5561）。
  - `ssid`、`signal`（0–100，NetworkManager 百分比，不是 dBm）、`ip4`、`ip6`、`mac`、`iface`：未连接时为 `null`（字段始终出现，proto:5563-5575）。
  - `joining`（仅在 `net.connect` 进行中出现，proto:5576-5583、5588-5597）：`{"ssid":"Home","step":"authenticating","elapsed_seconds":6,"timeout_seconds":55}`；`step` 取值 `scanning` / `associating` / `authenticating` / `key_rejected` / `addressing`（proto:5602-5615）。
- 错误：`-32603`（NetworkManager 后端失败，configd/src/main.rs:650-658）。
- 注意：`net.status` 和 `net.connect` 在不同通道，`net.connect` 进行中也能立即回答（proto:2018-2022）。

#### `net.scan`
- route:157；proto:1258；configd / Slow（proto:2017）
- 作用：扫描附近 wifi，按信号强到弱排序（proto:5643）。会重新扫一遍，最多等约 10 s（app-path-design.md §2.2 第三条）。
- params：`{}`
- result（`NetScanResult`，proto:5645-5647；`Network`，proto:5633-5641）：

```json
{"networks":[{"ssid":"Home","signal":80,"security":"wpa_psk","saved":true},{"ssid":"Cafe","signal":40,"security":"open","saved":false}]}
```

  - `security`：`open` / `wep` / `wpa_psk` / `wpa3_sae` / `enterprise`（proto:5621-5630）。`enterprise` 不支持加入。
  - `saved`：机器人上已有该网络的配置。
- 建议超时 60 s。

#### `net.connect`
- route:174；proto:1260；configd / Operation（proto:2022）
- 作用：加入 wifi 并保存。最长约 55 s 才回答（扫描 ≤10 s + 激活 ≤45 s，app-path-design.md §2.2 倒数第二条）。
- params（`NetConnectParams`，proto:4388-4394）：

```json
{"ssid":"Home","psk":"my-passphrase"}
```

  - `psk`：开放网络省略；可以是口令，也可以是 64 位十六进制 PSK（proto:4390-4391）。
- result（`ConnectResult`，按 `outcome` 区分，proto:5669-5683）：

```json
{"outcome":"connected","ssid":"Home","ip4":"192.168.1.42"}
{"outcome":"failed","reason":"bad_key","detail":"…NetworkManager 原话…"}
```

  - `reason`：`bad_key`（密码错，让用户重输）/ `not_found`（看不到该 SSID）/ `timeout`（多半是 DHCP，可重试）/ `unsupported`（企业网络，或加密网络没给 psk）/ `other`（proto:5656-5666）。
  - `detail` 只用于工单，不作为主要提示（proto:5679-5681）。
- 注意：
  - 隐藏 SSID 不支持（预检会当作 not_found 拒绝，app-path-design.md §2.2）。
  - 重新配同一个 SSID 会先删除旧配置；失败时该 SSID 不留配置（app-path-design.md §2.2「Re-provisioning」）。
  - 如果替换的正是当前在用的网络，机器人会先断网；蓝牙不受影响。
  - **建议**：发出后每 2 s 发一次 `net.status` 显示进度（duckctl 的做法，duckctl/src/main.rs:133-143），超时设 70 s 左右。
  - 密码以明文 JSON 经过蓝牙链路，见 §8。

#### `net.forget`
- route:175；proto:1262；configd / Prompt（proto:1990）
- params（`NetForgetParams`，proto:4417-4419）：`{"ssid":"Home"}`
- result（`ForgetResult`，proto:5687-5691）：`{"removed":true}`；`false` 表示本来就没有，不是错误。

### 6.3 系统（configd）

#### `system.info`
- route:178；proto:1265；configd / Prompt（proto:1991）
- params：`{}`
- result（`SystemInfoResult`，proto:5701-5727；configd/src/main.rs:547-555）：

```json
{"name":"duck-c51b","serial":"bb7b734a7717ac41","uptime_seconds":3600}
```

  - `serial`：SoC 序列号，可能为 `null`；**App 用它当机器人的长期主键**。
  - `simulated`：仅为 `true` 时出现（仿真机器人，proto:5714-5726）。

#### `system.setName`
- route:179；proto:1271；configd / Prompt（proto:1994）
- params（`SetNameParams`，proto:4423-4425）：`{"name":"小黄鸭"}`
- result（`SetNameResult`，proto:5731-5735）：`{"name":"小黄鸭"}` —— **显示返回值，不要显示自己发的值**（会被去空白、去控制字符、截断到 24 个字符，configd/src/store.rs:101-104、198-219）。
- 错误：清洗后为空 → `-32602`，`a name must have at least one printable character`（configd/src/store.rs:107-112；configd/src/main.rs:556-567）。
- 注意：约 5 s 后广播名更新（btd/src/bluez.rs:166）。手机系统可能缓存旧名字。

#### `system.services`
- route:184；proto:1267；configd / Prompt（proto:1992）
- params：`{}`
- result：**直接是数组**（configd/src/main.rs:524；configd/src/units.rs:61-67），元素为 `ServiceUnit`（proto:5954-5962）：

```json
[{"unit":"robotd.service","state":"active","identity":{"service":"robotd","version":"0.14.2","pid":812}}]
```

  - `state`：`active` / `restarting` / `failed` / `inactive` / `absent` / `unknown`（proto:5920-5937）。
  - `identity`（可选）：`service`、`version`、`pid`，以及可选的 `revision`、`built_at`、`exe`（proto:7033-7047）。
  - 列出的单元固定为 updaterd、robotd、configd、btd、padd、netpadd、autod、mediad、tofd、nfcd、mapd（configd/src/units.rs:42-54）。

#### `system.logs`
- route:203；proto:1269；configd / Prompt（proto:1993）
- params（`LogsParams`，proto:5973-5986，**三个字段都必填**）：

```json
{"unit":"robotd","lines":100,"boot":0}
```

  - `unit`：`robotd` 或 `robotd.service` 均可；只接受 §6.3 `system.services` 那 11 个单元加 `bluetooth`、`NetworkManager`（configd/src/logs.rs:38-47、67-79）。
  - `lines`：最多 500（proto:5989）。`boot`：0 = 本次开机，-1 = 上一次……
- result（`LogsResult`，proto:6005-6019）：`{"unit":"robotd.service","lines":["…","…"],"truncated":false}`。总字节上限 48 KiB（proto:6001），单行超过 2 KiB 会截断（configd/src/logs.rs:49-62）。
- 错误：未知单元 → `-32602`（configd/src/logs.rs:81-90）；读日志失败 → `-32603`。
- 注意：回答可能有几十 KB，**放在用户点击时再请求**，不要自动刷新。

#### `system.reboot`
- route:208；proto:1273；configd / Prompt（proto:1995）
- params：`{}`
- result（`RebootResult`，proto:5756-5758）：`{"in_seconds":3}`（configd/src/power.rs:20）。之后蓝牙断开。

### 6.4 机器人控制（robotd）

本节所有方法都走 robotd / Prompt（proto:1945-1982、2011、2015 除外已标注）。
大多数回答是 `IntentResult`（proto:5190-5194）：

```json
{"accepted":true}
{"accepted":true,"reason":"enabled — driving"}
{"accepted":false,"reason":"the policy is not driving — press Start on the pad"}
```

`reason` 可选。`accepted:false` 是**拒绝**，`reason` 可直接显示。

#### `robot.health`
- route:149；proto:904；robotd / Prompt（proto:1946）
- params：`{}`
- result（`HealthResult`，proto:4901-4976）：

```json
{"healthy":true,"battery":{"volts":7.6,"percent":64.0},"motors":{"hottest":"left_knee","max_c":41.0,"mean_c":35.2},"cpu_temp_c":52.1,"control_loop":{"target_hz":50.0,"achieved_hz":49.9,"ticks":123456,"missed":3,"last_tick_age_ms":12},"bus":{"consecutive_errors":0,"startup_failures":0},"imu":{"ready":true,"stale_blocks":0,"consecutive_stale_blocks":0}}
```

  - 必有：`healthy`、`bus`（proto:4902、4969-4972）。其余可选：`degraded`（仅 true 时出现）、`reason`、`battery`、`goal_pwm`（满占空比为 885，proto:5181）、`motors`、`cpu_temp_c`、`cpu_throttle`、`control_loop`、`imu`。
  - `battery.percent` 低于 30 显示「低」、低于 15 显示「严重」（proto:5174-5175）。
  - `bus.missing`：没应答的舵机 ID 列表（为空时省略，proto:5012-5018）。
  - `healthy:false` 且 `degraded:true` 表示是板子的问题（例如舵机没上电），不是软件版本的问题（proto:4903-4915）。

#### `robot.init`（起立）
- route:483；proto:952；robotd / Prompt（proto:1965）
- 作用：给关节上电并缓慢回到 home 姿态；不需要策略（proto:946-952）。
- params：`{}`；result：`IntentResult`，总是 `accepted:true`（robotd/src/main.rs:6584-6592）。
- 注意：**坐着的鸭子不要用 init 起立**，要用 `robot.do {"skill":"sit_toggle"}`；先读 `robot.policies` 的 `sitting` 判断（proto:3747-3755；route:478-482）。

#### `robot.enable`（开/关行走策略）
- route:274；proto:934；robotd / Prompt（proto:1964）
- params（`EnableParams`，proto:4256-4272）：`{"on":true}` 或 `{"on":false,"toggle":true}`
  - `on`：**必填**（没有 serde default）。`toggle:true` 时忽略 `on`，翻转当前状态（proto:4258-4271）。
- result：`{"accepted":true,"reason":"enabled — driving"}` 或 `"disabled — returning to the home pose"`（robotd/src/main.rs:6550-6577）。
- 注意：`robot.do`、`robot.move` 走路都要求策略在驱动（robotd/src/main.rs:6150-6154）。

#### `robot.rest`（坐下休息并断力）
- route:510；proto:970；robotd / Prompt（proto:1968）
- 作用：正在驱动时先用 sitstand 策略坐下、放到休息姿态，再断扭矩并重启所有舵机；结束时关节是软的，之后可以 `robot.init`（proto:965-970）。
- params：`{}`；result：`IntentResult`（总是 accepted，robotd/src/main.rs:6603-6606）。

#### `robot.rebootMotors`
- route:505；proto:964；robotd / Prompt（proto:1967）
- 作用：清除舵机锁存的硬件错误（过载/过热/电击）。**先断所有关节扭矩**——如果机器人站着会倒，App 要提醒用户先放倒或扶住（route:501-504）。
- params（`RebootMotorsParams`，proto:3593-3598）：`{"ids":[3,11]}`；`{"ids":[]}` 或 `{}` = 全部舵机。
- result：`IntentResult`（总是 accepted，robotd/src/main.rs:6609-6612）。

#### `robot.do`（做动作 / 技能）
- route:290；proto:981；robotd / Prompt（proto:1969）
- params（`DoParams`，proto:3600-3604）：`{"skill":"polite-bow"}`
  - 技能名不是固定枚举，从 `robot.policies` 的 `skills`（或 `robot.skills`）读出（proto:3579-3591）。内置名：`ground_pick`、`sit_toggle`（坐下↔站起），以及 `[emotions]` 里的表情（robotd/src/main.rs:6070-6095）。
- result：`IntentResult`。拒绝原因（robotd/src/main.rs:6142-6176）：
  - 策略没在驱动：`the policy is not driving — press Start on the pad` → 先 `robot.enable {"on":true}`；
  - 还没回到 home：`the robot is still going to its home pose; try again in a moment` → 约 1 s 后重试（proto:3732-3744）；
  - 姿态不对（例如坐着做站立技能）；
  - 不认识的名字：消息里列出这台机器人认识的全部名字。

#### `robot.move`（连续速度意图 —— 即将放开）

> **当前上游 route.rs 拒绝它**：route:256 `RobotMove(_) | RobotHead(_) | RobotLook(_) | RobotPose(_) | RobotMouth(_) => false`。
> 我们将修改 route.rs 只放开 `RobotMove`（其余四个仍拒绝）。改完后它走 robotd / Prompt（proto:1960）。
> 同时要改 route.rs 里的测试 `teleop_stays_off_the_radio`（route:955-978），它断言 `robot.move` 被拒绝。

- 方法名：`robot.move`（proto:925）
- params（`MoveParams`，proto:2876-2885，带 `serde(default)`，缺省字段为 0）：

```json
{"vx":0.20,"vy":0.0,"vyaw":0.0}
```

| 字段 | 单位 | 方向 | 出处 |
|---|---|---|---|
| `vx` | m/s | 正 = 前进 | proto:2879-2880 |
| `vy` | m/s | 正 = 向左 | proto:2881-2882 |
| `vyaw` | rad/s | 正 = 左转（俯视逆时针） | proto:2883-2884、2862-2866 |

- **没有头部字段**。头部是 `robot.head`（proto:2894-2908），蓝牙上仍然拒绝。
- 速度范围参考：手柄满杆是 vx +0.4 / −0.3，vy ±0.3，vyaw ±1.0（robotd-params/src/lib.rs:286-298）。机器人**不**按这个范围夹紧 `robot.move`，策略只会跟随它训练过的范围（robotd-params/src/lib.rs:265-267）。建议 App 摇杆按这组数映射。
- 回答：
  - 带 id：robotd 回 `{"accepted":true}`（robotd/src/main.rs:5333-5339）。
  - 不带 id：执行但不回答（同上）。
- **死人开关（deadman）**：robotd 在速度意图超过 `[safety] deadman_ms` 没刷新时把速度清零（「停下」，不是「瘫软」），默认 **500 ms**（robotd-params/src/lib.rs:3013-3014、3124；robotd/src/main.rs:2499、3026；deploy/robotd.toml:351）。
- **App 必须这样发**：
  1. 摇杆按住期间以 **10–20 Hz** 持续发 `robot.move`（周期 50–100 ms，远小于 500 ms）。
  2. 松手时立刻发一次零速度 `{"vx":0,"vy":0,"vyaw":0}`（建议连发 2–3 次，最后一次带 id 确认）。不能依赖 `robot.stop`——蓝牙上它被拒绝（route:528）。
  3. 建议：按下摇杆时第一条 `robot.move` **带 id**，以确认路由已放开——未放开时会收到 `14 PERMISSION_DENIED`；而不带 id 的被拒请求会被**静默丢弃**（btd/src/session.rs:206-212），App 会以为在发其实没生效。之后的流可以不带 id，省掉回答的通知流量。
  4. 前提：策略在驱动（先 `robot.init`，再 `robot.enable {"on":true}`）。
- 注意：
  - 激光追踪 / 自动足球开着时，客户端摇杆一偏转就优先（proto:1018-1023、1063-1070）。
  - 和其它 robotd 调用共用 Prompt 通道连接，robotd 处理很快，但 BLE 本身的延迟和吞吐在 20 Hz 下的表现未测，**「待确认」**。
  - robotd 用 `hello` 里的 `client` 给速度来源打标签（robotd/src/main.rs:5328-5335），但经 BLE 的 `hello` 是 updaterd 回答的，到不了 robotd，所以来源标签为空。只影响诊断显示，**「待确认」**是否需要处理。
  - 死人开关只是兜底，不是急停；蓝牙断开时机器人靠它在 0.5 s 内停下（route:521-527）。

#### `robot.sound`
- route:296；proto:1000；robotd / Prompt（proto:1972）
- params（`SoundParams`，proto:2979-2986）：`{"tag":"chirp"}`
  - `tag`：`alarm` / `greet` / `inquire` / `peck` / `chirp` / `coo` / `wheee` / `bwep`（proto:2941-2958）。
  - `hold`：只对 `wheee` 有意义；`true` 开始/保持（要持续发），`false` 结束（proto:2981-2985、987-995）。
- result：`IntentResult`；没有声音能力时 `accepted:false`（robotd/src/main.rs:6273-6284）。

#### `robot.volume` / `robot.setVolume`
- route:301；proto:1128、1130；robotd / Prompt（proto:1957）
- `robot.volume` params `{}`；`robot.setVolume` params（`VolumeParams`，proto:6143-6146）：`{"volume":60}`（0–100，超过 100 被拒）。
- result（`VolumeResult`，proto:6150-6157）：`{"volume":60,"applies":true}`；`applies:false` 表示这块板子没有可写的扬声器混音器。
- 错误：`robot.volume` 读失败 `-32603`；`robot.setVolume` 参数非法 `-32602`（robotd/src/main.rs:6354-6365）。

#### `robot.flashlight`
- route:323；proto:1003；robotd / Prompt（proto:1973）
- params（`FlashlightParams`，proto:3019-3030，全部可省略）：`{"on":true,"color":"blue","brightness":0.5}` 或 `{"toggle":true}`
  - `color`：`white`（默认）/ `red` / `green` / `blue` / `yellow` / `cyan` / `magenta`（proto:2991-3000）。`brightness` 0–1，省略为全亮。
- result：`IntentResult`；没有灯的板子 `accepted:false`（robotd/src/main.rs:6287-6303）。

#### `robot.theremin`
- route:308；proto:1017；robotd / Prompt（proto:1974）
- params（`ThereminParams`，proto:3035-3039）：`{"active":true}`
- result（`ThereminResult`，proto:3049-3054）：`{"accepted":true}`；拒绝原因：没声音 / 配置里没开 `[theremin] enabled` / ToF 没数据（robotd/src/main.rs:6188-6219）。

#### `robot.laserTrack`
- route:320；proto:1026；robotd / Prompt（proto:1975）
- params（`LaserTrackParams`，proto:3105-3108）：`{"active":true}`
- result（`LaserTrackResult`，proto:3117-3121）：总是 `{"accepted":true}`（robotd/src/main.rs:6224-6231）。打开时会关掉足球。

#### `robot.soccer`
- route:320；proto:1071；robotd / Prompt（proto:1976）
- params（`SoccerParams`，proto:3432-3436）：`{"active":true,"autonomous":true}`（`autonomous` 可省略，默认 false）
- result：`IntentResult`，总是 accepted（robotd/src/main.rs:6236-6242）。打开时关掉激光追踪。

#### `robot.autonomous`
- route:320；proto:1079；robotd / Prompt（proto:1977）
- params（`AutonomyParams`，proto:3441-3443）：`{"active":true}`
- result：`IntentResult`，总是 accepted（robotd/src/main.rs:6251-6263）。只到下次开机为止（proto:1072-1079）。

#### `robot.mode`
- route:339；proto:1099；robotd / Prompt（proto:1951）
- params：`{}`
- result（`ModeResult`，proto:3655-3679）：

```json
{"mode":"walk","soccer":{"active":true,"autonomous":false},"laser":true}
```

  - `mode`：`walk` / `roller`。`soccer` 只在足球模式开时出现；`autonomous`、`laser`、`theremin`、`flashlight` 只在为 `true` 时出现。
  - 建议：首页每几秒读一次，用来显示各开关的真实状态（route:335-338）。

#### `robot.policies`
- route:393；proto:1113；robotd / Prompt（proto:1948）
- params：`{}`
- result（`PoliciesResult`，proto:3714-3769；`PolicySlot`，proto:3774-3790）：

```json
{"mode":"walk","enabled":true,"slots":[{"slot":"walk","path":"/opt/robot/policies/current/alpha_walking.onnx","origin":"official","overridden":false,"error":null}],"skills":["polite-bow","kick_left"],"homed":true,"sitting":false}
```

  - `skills`：`robot.do` 认的名字（空时省略）。
  - `homed`：false 时 `robot.do` 会被拒，约 1 s 后自愈（proto:3732-3745）。
  - `sitting`：true 时起立用 `robot.do sit_toggle`，false 时用 `robot.init`（proto:3747-3755）。
  - `change_error`：最近一次整体重载失败的原因（proto:3757-3768）。

#### `robot.loadPolicy`
- route:367；proto:1137；robotd / Prompt（proto:1980）
- params（`LoadPolicyParams`，proto:3694-3705）：`{"slot":"walk","path":"/abs/path/policy.onnx"}`；省略 `path` = 恢复该槽默认。
  - `slot`：`walk` / `stand` / `sitstand` / `ground_pick` / `kick_left` / `kick_right` / `roulade`（proto:3697-3699）；`path` 必须是绝对路径（proto:3701-3704）。
- result：`IntentResult`（robotd/src/main.rs:6413-6419、5888-5892）。真正切换在几秒后回 home 时发生，用 `robot.policies` 看结果（proto:1132-1137）。
- 注意：**会写进配置文件，重启后仍生效**（route:358-366）。

#### `robot.reloadPolicies`
- route:406；proto:1145；robotd / Prompt（proto:1981）
- params：`{}`；result：`IntentResult`；策略被禁用时拒绝（robotd/src/main.rs:6431-6440）。

#### `robot.skills` / `robot.setSkill` / `robot.removeSkill`
- route:388；proto:1300-1302；robotd / **Slow**（proto:2015）
- `robot.skills` params `{}`；result（`SkillsResult`，proto:6130-6138）：`{"skills":[SkillParams…],"built_in":["sit_toggle","ground_pick"]}`。
- `robot.setSkill` params（`SkillParams`，proto:6079-6119）：

```json
{"name":"polite-bow","path":"/abs/path/bow.onnx","duration":2.5,"command":[0,0,0],"entry_pose":"standing"}
```

  - 只有 `name` 必填；其余 `path`、`duration`（新技能必填）、`command`、`unwind`、`unwind_s`、`chain`、`action_scale`、`gain_ratio`、`entry_pose`（`standing`/`seated`）可选；`overridden` 只读（proto:6080-6118）。
- `robot.removeSkill` params（`SkillNameParams`，proto:6124-6126）：`{"name":"polite-bow"}`
- 两个写操作的 result：`IntentResult`（robotd/src/main.rs:5564-5568、5688-5692）。写配置并重载，之后机器人会先回 home。

#### `robot.model`
- route:396；proto:1117；robotd / Prompt（proto:1949）
- params：`{}`；result（`ModelResult`，proto:5417-5438）：`asset`、`trunk_height_m`、`joint_names`、`head_joints`、`tof_beams`、`tof_fov_deg`、`frames_at_zero`、`skeleton`。静态几何，一个会话问一次即可。回答大小未测，**「待确认」**。

#### `robot.vetbook` / `robot.vetbookNote`
- route:401；proto:1120、1122；robotd / Prompt（proto:1950、1953）
- `robot.vetbook` params `{}`；result 为整本「病历」（`Vetbook`，duck-ipc-proto/src/vetbook.rs:34-51）：`schema`、`opened`、`life`（累计时长与计数，vetbook.rs:56-120）、`motors`（每关节的舵机记录，vetbook.rs:258-270）、`events`（vetbook.rs:353-360）等。较大，按需请求。
- `robot.vetbookNote` params（`VetbookNoteParams`，vetbook.rs:376-378）：`{"text":"重新粘了嘴"}`；result：`IntentResult`（robotd/src/main.rs:6366-6372）。

### 6.5 软件更新、系统更新、遥测（updaterd）

组件名目前只有 `daemon`（deploy/updater.toml:86）。版本号是 semver 字符串，例如 `"0.14.2"`。

#### `update.status`
- route:98；proto:887；updaterd / Prompt（proto:1901）
- params：`{}`
- result：**数组**，元素为 `ComponentStatus`（updater/src/ipc.rs:1055；proto:4578-4629）：

```json
[{"component":"daemon","installed":"0.14.2","phase":"idle","healthy":true,"pinned":null,"last_attempt":null,"last_checked":1765300000}]
```

  - `phase`：`idle` / `preflight` / `checking` / `downloading` / `verifying` / `extracting` / `running_pre_hook` / `swapping` / `running_post_hook` / `applying` / `health_gate` / `committing` / `rolling_back`（proto:4551-4565）。
  - 更新进行中会返回缓存快照，不阻塞（updater/src/ipc.rs:1055-1070）。

#### `update.check`
- route:97；proto:881；updaterd / Slow（proto:1898）
- params（`ComponentParams`，proto:2859-2861）：`{"component":"daemon"}`
- result（`CheckResult`，按 `state` 区分，proto:4666-4684）：

```json
{"state":"up_to_date","installed":"0.14.2"}
{"state":"available","installed":"0.14.2","candidate":"0.15.0","mandatory":false,"changelog":null}
{"state":"incompatible","candidate":"0.15.0","reason":"…"}
```

- 错误：更新进行中 → `1 BUSY`（updater/src/ipc.rs:629-638）。

#### `update.apply`
- route:96；proto:882；updaterd / Operation（proto:1891-1893）
- params（`ApplyParams`，proto:4342-4347；`Target`，proto:4277-4309；`ApplyOptions`，proto:4313-4338）：

```json
{"component":"daemon","target":"latest","options":{"dry_run":false,"interrupt_sessions":false}}
```

  - `target`（serde 外部标签枚举，snake_case）：`"latest"`、`{"exact":"0.15.0"}`、`{"ref":"my-branch"}`、`"staging"`、`{"staging_exact":"0.15.0"}`。
  - `options` 可省略；`from_dir` 是机器人本地目录，App 不要用。
- result（`ApplyResult`，按 `outcome` 区分，proto:4687-4725）：`applied {from,to}` / `already_current {version, stale?}` / `dry_run_passed {candidate}` / `rolled_back {attempted,reverted_to,reason}` / `stuck {version,reason}`。
- 错误：`1 BUSY`（已有更新在跑）、`16 SESSIONS_CONNECTED`（问用户后带 `interrupt_sessions:true` 重发）及其它更新类错误码。
- 注意：
  - **先 `update.subscribe` 再 `update.apply`**，两者在不同通道（route:1010-1041）。
  - 更新时 btd 自己也会被重启，回答发出约 5 s 后蓝牙断开（mobile-app.md §4）。App 要自动重连、重新认证、重新订阅；updaterd 会把最新进度重放给新订阅者（mobile-app.md §4 第三段；updater/src/ipc.rs:1176-1178）。
  - 两次进度间最长沉默 600 s（proto:718）。

#### `update.subscribe`
- route:99；proto:891；updaterd / **Stream**（proto:1942）
- params：`{}`
- **永远没有带 id 的回答**；只会陆续收到 `update.progress` 推送（§5.3）。订阅时先重放每个组件的最新进度（updater/src/ipc.rs:1169-1190）。
- 注意：每个蓝牙会话**只订阅一次**。Stream 通道的连接一旦开始推送就不再读新请求，第二次订阅会石沉大海（route:1043-1060；app-path-design.md §3.5）。重连后的新会话需要重新订阅。
- `Progress` 字段：`component`、`phase`、`percent`（0–100 或 null）、`detail`（字符串或 null）（proto:4568-4575）。

#### `update.log`
- route:102；proto:889；updaterd / Prompt（proto:1902）
- params（`LogParams`，proto:4366-4368，必填）：`{"limit":20}`
- result：`LogEntry` 数组（updater/src/engine.rs:598-600；proto:4728-4744）：`{"at":1765300000,"component":"daemon","from":"0.14.1","to":"0.14.2","outcome":{"kind":"success"},"run":12}`。`outcome.kind`：`success` / `rolled_back` / `aborted` / `stuck`（后三者带 `reason`，proto:4747-4762）。

#### `update.show`
- route:110；proto:890；updaterd / Prompt（proto:1906）
- params（`ShowParams`，proto:4373-4377）：`{"run":12}`；`{}` 表示最近一次。
- result（`RunTranscript`，proto:4870-4879）：`run`、`component`、`events`（`RunRecord` 数组，每条是 `{"at":…,"event":"phase",…}` 这样的扁平对象，proto:4772-4866）、`available`。
- 注意：通常几 KB，病态情况可到 2 MB 级别的上限（route:103-110）；**只在用户点击时请求**。超过 64 KiB 的回答客户端缓冲会装不下，**「待确认」**实际最大尺寸。

#### `update.listInstalled`
- route:111；proto:888；updaterd / Prompt（proto:1902）
- params：`{"component":"daemon"}`
- result：`InstalledRelease` 数组（updater/src/engine.rs:565；proto:4658-4664）：`{"version":"0.14.2","active":true,"golden":false,"source_revision":"abc1234"}`。

#### `update.rollback` / `update.select`
- route:129、130；proto:883、885；updaterd / Operation（proto:1891）
- `update.rollback` params：`{"component":"daemon"}`；`update.select` params（`SelectParams`，proto:4351-4354）：`{"component":"daemon","version":"0.14.1"}`
- result：`ApplyResult`（同 `update.apply`）。错误：`1 BUSY` 等。

#### `os.status` / `os.check`
- route:141；proto:1213、1215；updaterd / Prompt、Slow（proto:1932、1934）
- params：`{}`
- result（`OsStatus`，proto:4075-4100）：`machine`、`channel`、`slot`（`A`/`B`）、`installed_build`、`available`（`{version,build,size}`，proto:4105-4110）、`other`（`{slot,build,good,installed}`，proto:4115-4123）、`builds`（`[{channel,build,version}]`，proto:4128-4132）、`phase`（`idle`/`checking`/`downloading`/`installing`/`rebooting`）、`progress`（0–100）、`message`、`last_result`。不知道的字段为 `null`。
- 错误：非 A/B 镜像 → `15 NOT_SUPPORTED`（proto:1207-1210）。

#### `os.apply` / `os.switch`
- route:142；proto:1221、1223；updaterd / Operation（proto:1938）
- `os.apply` params（`OsApplyParams`，proto:4030-4039）：`{}`（频道最新）或 `{"build":"20261028093000","interrupt_sessions":false}`；`os.switch` params（proto:4044-4048）：`{}` 或 `{"interrupt_sessions":true}`。
- result：`OsStatus`，在更新**开始后**就回答；随后机器人重启，蓝牙断开；重启后看 `os.status.last_result`（proto:1217-1221）。
- 错误：`1 BUSY`、预检错误（updater/src/ipc.rs:773-803）。

#### `telemetry.status` / `telemetry.set`
- route:146；proto:1232、1234；updaterd / Prompt（proto:1940）
- `telemetry.set` params（`TelemetrySetParams`，proto:4053-4055）：`{"enabled":false}`
- result（`TelemetryResult`，proto:4059-4065）：`{"enabled":false,"active":false}`。

### 6.6 策略 / 检测器 / 账号（updaterd）

#### `policy.check` / `detector.check`
- route:417、435；proto:1156、1170；updaterd / Prompt（proto:1910、1913）
- params：`{}`
- result（`PolicyCheckResult`，proto:3809-3821）：`{"repo":"…","installed":"v1","available":"v2","versions":["v2","v1"],"unreachable":null}`。

#### `policy.install` / `detector.install`
- route:431、435；proto:1158、1172；updaterd / Prompt（proto:1910、1913）
- params（`PolicyInstallParams`，proto:3795-3800）：`{}`（最新）或 `{"version":"v2"}`
- result（`PolicyInstallResult`，proto:3826-3835）：`{"installed":"v2","previous":"v1","reloaded":true}`。
- 错误：`1 BUSY`（updater/src/ipc.rs:659-676、684-701）。
- 注意：下载可能较慢，虽然在 Prompt 通道，建议超时设 120 s 以上（**「待确认」**实际耗时；检测器约 14 MB，proto:1911-1912）。`detector.install` 会重启 mediad。

#### `policy.fetch`
- route:431；proto:1160；updaterd / Prompt（proto:1916）
- params（`PolicyFetchParams`，proto:3840-3849）：`{"repo":"org/name","revision":"main","file":"policy.onnx"}`（只有 `repo` 必填）
- result（`PolicyFetchResult`，proto:3860-3901）：`path`（用于 `robot.loadPolicy` / `robot.setSkill`）、`repo`、`revision`、`commit`、`file`、`origin`、`name`、`description`、`kind`、`duration_s`、`action_scale`、`unwind_s`、`idle`、`encoding`、`chain`、`schema_version`、`entry_pose`。来自清单的字段是**不可信的展示文本**。

#### `policy.search`
- route:417；proto:1162；updaterd / Prompt（proto:1916）
- params（`PolicySearchParams`，proto:3906-3908）：`{"query":"microduck"}`
- result（`PolicySearchResult`，proto:4145-4173）：`{"models":[{"id":"org/name","origin":"community","likes":3,"downloads":120,"description":"…","preview":"https://…"}]}`。

#### `account.login` / `account.status` / `account.logout`
- route:455；proto:1187-1191；updaterd / Slow、Prompt、Prompt（proto:1923、1926）
- `account.login` params（`AccountLoginParams`，proto:3913-3930）：`{}` 或 `{"force":true}`。**必须带 params 对象**（没有允许省略）。
- `account.login` result（`AccountLoginResult`，proto:3937-3961）：`{"user_code":"ABCD-EFGH","verification_uri":"https://huggingface.co/…","verification_uri_complete":"…","expires_in":300,"interval":5}`。
  - **醒目显示 `user_code`，不要自动打开浏览器**（proto:3938-3955）。然后轮询 `account.status`。
  - 错误：已登录 → `-32602`（消息点名账号）；已有未完成的码 → `1 BUSY`；带 `force:true` 可覆盖（proto:3914-3922）。
- `account.status` result（`AccountStatusResult`，proto:3969-3977）：`{"account":{"username":"alice","token_expires_in":3500,"refreshable":true},"login":null,"last_error":null}`。
- `account.logout` result（`AccountLogoutResult`，proto:4136-4140）：`{"was":"alice"}` 或 `{"was":null}`。

#### `vetbook.share`
- route:460；proto:1196；updaterd / Slow（proto:1929）
- params（`VetbookShareParams`，proto:3998-4004）：`{"listed":false}`（可省略）
- result（`VetbookShareResult`，proto:4009-4023）：`url`、`image`、`dataset`、`card`、`listed`。

### 6.7 手柄（pad.*）

#### `pad.status`
- route:220；proto:1293；configd / Prompt（proto:1998）
- params：`{}`
- result（`PadStatusResult`，proto:6023-6027；`Pad`，proto:5764-5782）：

```json
{"pads":[{"mac":"78:86:2E:BB:13:28","name":"Xbox Wireless Controller","paired":true,"trusted":true,"connected":true,"battery":{"level":"medium","charging":false}}],"driver":"active"}
```

  - `battery.level`：`full` / `medium` / `low` / `critical` / `empty`（proto:5799-5805）；`driver` 是 padd 的 `UnitState`。

#### `pad.pair`
- route:221；proto:1295；configd / Operation（proto:2022）
- params（`PadPairParams`，proto:4473-4488，可省略）：`{}` 或 `{"mac":"78:86:2E:BB:13:28","timeout_seconds":30}`
  - 默认找 15 s，最多 120 s，0 = 只看一次（configd/src/pad.rs:41、47、71-78）。
- result（`PadPairResult`，按 `outcome` 区分，proto:6052-6070）：`{"outcome":"paired","pad":{…}}` 或 `{"outcome":"failed","reason":"ambiguous","detail":null,"candidates":[…]}`。
  - `reason`：`not_found` / `ambiguous`（多个手柄在配对，带 `candidates`，用 `mac` 重试）/ `timeout` / `no_adapter` / `rejected` / `other`（proto:6032-6047）。
- 注意：手机连着机器人蓝牙时，手柄可能无法主动回连（mobile-app.md §7 最后一行「fault 3」）。

#### `pad.forget`
- route:222；proto:1297；configd / Prompt（proto:1999）
- params（`PadForgetParams`，proto:4497-4499）：`{"mac":"78:86:2E:BB:13:28"}`
- result（`PadForgetResult`，proto:6203-6207）：`{"removed":true}`。

#### `pad.bindings` / `pad.bind`
- route:378；proto:1298、1299；**robotd** / Prompt（proto:2011）
- `pad.bindings` result（`PadBindingsResult`，proto:6180-6183；`PadBinding`，proto:6187-6199）：`{"bindings":[{"button":"x","skill":"polite-bow","overridden":true}]}`；`skill` 为空字符串 = 关闭；`error` 表示绑定了不存在的技能。
- `pad.bind` params（`PadBindParams`，proto:6162-6176）：`{"button":"x","skill":"polite-bow"}`
  - `button`：`a` / `b` / `x` / `y` / `lb` / `rb`；`skill`：名字 = 执行该技能；`""` = 关闭；**省略** = 恢复出厂（proto:6163-6175）。
- `pad.bind` result：`IntentResult`（robotd/src/main.rs:5847）。写配置文件。

### 6.8 NFC 与相册（nfcd）

#### `nfc.write` / `nfc.read`
- route:558、560；proto:1035、1042；nfcd / Operation（proto:2036）
- `nfc.write` params（`NfcWriteParams`，proto:3135-3141）：`{"text":"walk_mode","timeout_s":20}`；`nfc.read` params（proto:3161-3166）：`{}` 或 `{"timeout_s":20}`。等待时间默认 20 s、最多 120 s（proto:3144-3146）。
- `nfc.write` result（`NfcWriteResult`，proto:3297-3305）：`{"written":true,"uid":"04:a1:…"}` 或 `{"written":false,"reason":"…"}`。
- `nfc.read` result（`NfcReadResult`，proto:3182-3195）：`{"read":true,"uid":"04:a1:…","records":[{"type":"text","value":"walk_mode"}]}`；`type` 为 `text` / `uri`（proto:3287-3292）。
- 注意：用户要把标签碰到鸭子头上；客户端超时 = `timeout_s` + 余量。

#### `photo.list`
- route:567；proto:1046；nfcd / Prompt（proto:2039）
- result（`PhotoListResult`，proto:3200-3217）：`{"photos":[{"name":"2026-11-11_14-03-27","bytes":184233,"taken_s":1762869807}]}`（最新的在前）。

#### `photo.get`
- route:567；proto:1050；nfcd / Prompt（proto:2039）
- params（`PhotoGetParams`，proto:3222-3236）：`{"name":"2026-11-11_14-03-27","preview":true,"offset":0,"len":16384}`；只有 `name` 必填。
  - 每次最多 16 KiB（proto:3247）；`preview:true` 取长边 360 像素的缩略图（proto:3249）。
- result（`PhotoChunk`，proto:3259-3268）：`{"name":"…","total":184233,"offset":0,"data":"<base64>"}`；`data` 为空表示到末尾。
- 用法：`offset` 从 0 开始，每次加上解码后的字节数，直到 `offset >= total`。

#### `photo.delete`
- route:567；proto:1052；params（proto:3273-3276）：`{"name":"…"}`；result（proto:3281-3284）：`{"deleted":true}`。

#### `photo.take`
- route:573；proto:1062；nfcd / Prompt（proto:2042）
- params：`{}`；result：`IntentResult`，在拍照流程**开始时**回答，照片约 7 s 后出现在 `photo.list`（proto:1053-1062）。

### 6.9 蓝牙上被拒绝的方法（会收到 `14 PERMISSION_DENIED`）

`system.pairingPin`、`system.setPairingPin`（route:229）、`update.pin`（route:237）、`update.resetToGolden`（route:242）、
`robot.safeToRestart`、`robot.modelApi`（route:248）、`robot.head`、`robot.look`、`robot.pose`、`robot.mouth`（route:256，
以及在打补丁前的 `robot.move`）、`robot.chorale`（route:311）、`chorale.*`（route:328）、`robot.shutdown`（route:333）、
`robot.setMode`（route:344）、`robot.vetbookTally`（route:462）、`robot.relax`（route:519）、`robot.stop`（route:528）、
`robot.subscribe`（route:534）、`pad.input`（route:543）、`tof.stream`（route:550）、`head_imu.stream`（route:552）、
`map.*`（route:577）。

---

## 7. 典型流程

下面的 `→` 为手机写出的行，`←` 为收到的行。id 只是示例。

### 7.1 首次配网

```
[扫描] 无过滤扫描，找到名字 duck-c51b、服务 UUID 6f5d2a10…、厂商数据 FF FF 00 00 00 00（没有 IP）
[连接] connect → discover → read(6f5d2a11…) → 系统弹配对框 → 读到 0x45 (=69)
[订阅] setNotify(6f5d2a11…, true)
→ {"jsonrpc":"2.0","id":1,"method":"system.authenticate","params":{"pin":"000000"}}      （带响应写）
← {"jsonrpc":"2.0","id":1,"result":{"authenticated":true,"attempts_remaining":3}}
→ {"jsonrpc":"2.0","id":2,"method":"system.info","params":{}}
← {"jsonrpc":"2.0","id":2,"result":{"name":"duck-c51b","serial":"bb7b734a7717ac41","uptime_seconds":95}}
   （App 以 serial 为主键保存这台机器人，同时保存 iOS 外设 identifier）
→ {"jsonrpc":"2.0","id":3,"method":"net.scan","params":{}}
← {"jsonrpc":"2.0","id":3,"result":{"networks":[{"ssid":"Home","signal":80,"security":"wpa_psk","saved":false}]}}
→ {"jsonrpc":"2.0","id":4,"method":"net.connect","params":{"ssid":"Home","psk":"my-passphrase"}}
   每 2 s：
→ {"jsonrpc":"2.0","id":5,"method":"net.status","params":{}}
← {"jsonrpc":"2.0","id":5,"result":{"state":"connecting","ssid":null,…,"joining":{"ssid":"Home","step":"authenticating","elapsed_seconds":6,"timeout_seconds":55}}}
   …
← {"jsonrpc":"2.0","id":4,"result":{"outcome":"connected","ssid":"Home","ip4":"192.168.1.42"}}
   （若 outcome=failed 且 reason=bad_key：提示重输密码，再次 net.connect）
→ {"jsonrpc":"2.0","id":9,"method":"system.setName","params":{"name":"小黄"}}       （可选）
← {"jsonrpc":"2.0","id":9,"result":{"name":"小黄"}}
```

几秒后广播里的 IPv4 变成 `C0 A8 01 2A`（192.168.1.42），名字变成新名字。

### 7.2 起立 / 坐下 / 做动作

```
→ {"jsonrpc":"2.0","id":10,"method":"robot.policies","params":{}}
← {…"result":{"mode":"walk","enabled":true,"slots":[…],"skills":["polite-bow"],"homed":true,"sitting":false}}

起立：
  sitting=false → {"jsonrpc":"2.0","id":11,"method":"robot.init","params":{}}
  sitting=true  → {"jsonrpc":"2.0","id":11,"method":"robot.do","params":{"skill":"sit_toggle"}}
                  （robot.do 要求策略在驱动，所以 sitting=true 时先 robot.enable）
开始驱动：
→ {"jsonrpc":"2.0","id":12,"method":"robot.enable","params":{"on":true}}
← {"jsonrpc":"2.0","id":12,"result":{"accepted":true,"reason":"enabled — driving"}}

做动作：
→ {"jsonrpc":"2.0","id":13,"method":"robot.do","params":{"skill":"polite-bow"}}
← {"jsonrpc":"2.0","id":13,"result":{"accepted":true}}
   若 reason 为 "the robot is still going to its home pose…"：1 s 后重试

坐下：
→ {"jsonrpc":"2.0","id":14,"method":"robot.do","params":{"skill":"sit_toggle"}}
坐下并断力休息：
→ {"jsonrpc":"2.0","id":15,"method":"robot.rest","params":{}}
```

`robot.do` 的拒绝条件见 robotd/src/main.rs:6142-6176；`sit_toggle` 见 robotd/src/main.rs:6077-6080。
「起立前是否必须 `robot.init` 再 `robot.enable`，还是单独 `robot.enable` 就能把瘫软的机器人带起来」：
proto:939-941 说 enable「可以顺带」把瘫软的机器人带起来，具体行为以实机为准，**「待确认」**。

### 7.3 摇杆走路（`robot.move` 放开后）

```
前提：已 robot.init + robot.enable {"on":true}

按下摇杆：
→ {"jsonrpc":"2.0","id":20,"method":"robot.move","params":{"vx":0.2,"vy":0,"vyaw":0}}
← {"jsonrpc":"2.0","id":20,"result":{"accepted":true}}
   （如果收到 error code 14：这台机器人的 btd 还没放开 robot.move）

按住期间，每 50–100 ms 一条（不带 id）：
→ {"jsonrpc":"2.0","method":"robot.move","params":{"vx":0.25,"vy":0.0,"vyaw":0.3}}
→ {"jsonrpc":"2.0","method":"robot.move","params":{"vx":0.25,"vy":0.0,"vyaw":0.2}}
…

松手：
→ {"jsonrpc":"2.0","method":"robot.move","params":{"vx":0,"vy":0,"vyaw":0}}
→ {"jsonrpc":"2.0","id":21,"method":"robot.move","params":{"vx":0,"vy":0,"vyaw":0}}
← {"jsonrpc":"2.0","id":21,"result":{"accepted":true}}
```

即使松手的零速度丢了，robotd 也会在最后一条速度之后 500 ms 把速度清零（§6.4 `robot.move`）。
App 进入后台、蓝牙断开、摇杆控件失焦时都应停止发送并（尽量）发零速度。

---

## 8. 已知限制与安全说明（照实写）

1. **链路层只有 just-works 配对**：加密但不认证身份，配对瞬间在场的主动攻击者可以中间人（btd/src/pairing.rs:19-30；btd/src/agent.rs:1-8）。
2. **加密默认状态有矛盾**：代码默认要求加密（btd/src/main.rs:123），但 route:158-172 和 app-path-design.md §5.5 仍写着「默认关闭、PIN 和 wifi 密码明文」。若机器人带了 `--insecure-no-pairing`，**PIN 和 wifi 密码会以明文出现在空中**，范围内任何人都能嗅探（btd/src/main.rs:153-160）。我们机器上的实际状态**「待确认」**。
3. **PIN 在链路上以 JSON 明文传输**（`{"pin":"…"}`），只受链路层加密保护（见上一条）；PIN 本身只是应用层门禁（btd/src/pairing.rs:19-30）。
4. **出厂 PIN `000000` 是公开的**；只证明「人在旁边」，不构成安全（configd/src/store.rs:28-37；btd/src/session.rs:276-282 每次用默认 PIN 登录都会打 warn）。标签派生的 PIN（序列号后 6 位）印在机器上，读得到标签的人就知道。
5. **wifi 密码**在 `net.connect` 里以 JSON 明文经过链路；机器人侧日志会屏蔽 `psk`（proto:4379-4413）。
6. **PIN 尝试次数只在会话内限制**（3 次），重连即重置，没有跨会话限速（app-path-design.md §5.6、§8.4）。
7. **没有「解除绑定」接口**：已配对手机一直保持配对（btd/src/pairing.rs:63-64；app-path-design.md §5.6）。
8. **一次只能一台手机**。第二台订阅会顶替第一台的会话（btd/src/bluez.rs:527-539），但机器人有手机连着时只发不可连接广播，正常情况下第二台连不上。
9. **断开后约 5 s 不可连接**（btd/src/bluez.rs:133、228-236、655-660）。
10. **iOS 后台会断开 GATT**，属正常现象，App 要能静默重连并重新认证（mobile-app.md §2 表格「take as a rule」第 4 条、§4）。
11. **大回答慢且有风险**：机器人没有真正的流控，只是每 16 条通知停 20 ms；在 20 字节 MTU 下约 7 KB 的回答曾把通知会话搞断（app-path-design.md §3.6）。手机 MTU 通常 512，问题小得多，但 `system.logs`、`update.show`、`robot.vetbook` 仍应按需请求。
12. **`robot.move` 不是急停**；`robot.stop` 在蓝牙上被刻意拒绝，真正的急停是物理的（route:521-527）。依赖 500 ms 死人开关兜底。
13. **蓝牙地址可能漂移**，会让 iOS 的外设 identifier 和所有绑定失效（app-path-design.md §8.6）。
14. **安全模式（PSK）**存在时，本文的 PIN 流程不适用（btd/src/secure.rs:1-5）。

---

## 9. 附录：最小客户端伪代码

语言无关，接近 Swift/Kotlin。重点：串行写、按换行重组、按 id 配对、每请求超时、摇杆定时器。

```text
const SERVICE = UUID("6f5d2a10-3b47-4c8e-9a1f-2d7e8c4b6019")   // duck-ble/src/gatt.rs:26
const RPC     = UUID("6f5d2a11-3b47-4c8e-9a1f-2d7e8c4b6019")   // duck-ble/src/gatt.rs:39
const MAX_REQUEST_LINE = 8192                                    // duck-ble/src/framing.rs:27
const MAX_REPLY_LINE   = 65536                                   // duck-ble/src/framing.rs:41

class DuckClient {
    var peripheral
    var rx = Bytes()
    var nextId = 1
    var pending: Map<Int, (Continuation, Timer)> = [:]
    var writeQueue = SerialQueue()          // 保证分段按顺序、一段写完再写下一段
    var onProgress: (Json) -> Void          // update.progress 推送

    // ---------- 连接 ----------
    async func open(p) {
        peripheral = p
        await connect(p, timeout: 20s)
        await discover(p, service: SERVICE, characteristic: RPC, timeout: 20s)
        let v = await read(RPC, timeout: 15s)          // 触发配对；gatt.rs:28-38
        if v[0] != 69 { log("robot API v\(v[0])，继续") }   // 只提示不拒绝
        await setNotify(RPC, true)                     // 先订阅后写；bluez.rs:457-466
    }

    async func authenticate(pin: String) -> Bool {
        let r = await call("system.authenticate", ["pin": pin], timeout: 15s, withResponse: true)
        if r.result.authenticated == true { return true }
        showError("PIN 错误，还剩 \(r.result.attempts_remaining) 次")
        return false                                   // 剩 0 次时机器人会关会话
    }

    // ---------- 发送 ----------
    async func call(method, params, timeout, withResponse = false) -> Json {
        let id = nextId; nextId += 1
        let line = jsonEncode(["jsonrpc":"2.0","id":id,"method":method,"params":params])
        return await withContinuation { c in
            pending[id] = (c, Timer(timeout) { pending.remove(id); c.fail("timeout \(method)") })
            writeLine(line, withResponse)
        }
    }

    func notify(method, params) {                      // 仅用于 robot.move
        writeLine(jsonEncode(["jsonrpc":"2.0","method":method,"params":params]), false)
    }

    func writeLine(line, withResponse) {
        var bytes = utf8(line) + [0x0A]
        precondition(bytes.count - 1 <= MAX_REQUEST_LINE)
        let n = max(20, peripheral.maximumWriteValueLength(withResponse))
        for chunk in bytes.chunked(n) {
            writeQueue.enqueue { await write(RPC, chunk, withResponse) }   // 串行
        }
    }

    // ---------- 接收 ----------
    func onNotification(value: Bytes) {
        if rx.count + value.count > MAX_REPLY_LINE { rx.clear(); return }
        rx.append(value)
        while let k = rx.firstIndex(of: 0x0A) {
            var line = rx.prefix(k); rx.removeFirst(k + 1)
            if line.last == 0x0D { line.removeLast() }
            if line.isEmpty { continue }
            let msg = jsonDecode(line)
            if let id = msg["id"], id != null, let (c, t) = pending.remove(id) {
                t.cancel()
                if msg["error"] != nil { c.fail(RpcError(msg.error.code, msg.error.message)) }
                else { c.resume(msg) }
            } else if msg["method"] == "update.progress" {
                onProgress(msg.params)
            } else if msg["id"] == null && msg["error"] != nil {
                log("机器人无法解析某一行：\(msg.error.message)")   // id:null 的 PARSE_ERROR
            }
        }
    }

    func onDisconnect() {
        rx.clear()
        for (_, (c, t)) in pending { t.cancel(); c.fail("disconnected") }
        pending.removeAll()
        // 会话已在机器人侧销毁：重连后必须重新 read → 订阅 → authenticate → 重新 update.subscribe
    }

    // ---------- 摇杆 ----------
    var stickTimer: RepeatingTimer?
    var stick = (vx: 0.0, vy: 0.0, vyaw: 0.0)

    async func stickDown() {
        // 第一条带 id，确认 robot.move 已经放开（未放开会得到 error 14）
        _ = try await call("robot.move", stickParams(), timeout: 2s)
        stickTimer = RepeatingTimer(every: 66ms) {      // ≈15 Hz，在 10–20 Hz 之间
            notify("robot.move", stickParams())          // 远小于 500 ms 死人开关
        }
    }
    func stickMoved(x, y, turn) {                         // 映射到 robotd-params/src/lib.rs:290-297 的范围
        stick = (vx: y >= 0 ? y*0.4 : y*0.3, vy: -x*0.3, vyaw: -turn*1.0)
    }
    async func stickUp() {
        stickTimer?.cancel(); stickTimer = nil
        stick = (0, 0, 0)
        notify("robot.move", stickParams())
        _ = try? await call("robot.move", stickParams(), timeout: 2s)
    }
    func stickParams() -> Json { ["vx": stick.vx, "vy": stick.vy, "vyaw": stick.vyaw] }
}
```

（`stickMoved` 里摇杆坐标到 vx/vy/vyaw 的符号取决于 UI 坐标系，这里假设 x 向右为正、y 向上为正、turn 向右为正。）

---

## 10. 待确认项汇总

1. **加密默认状态**：main.rs:123 默认要求配对加密，route:158-172 与 app-path-design.md §5.5 写「默认关闭」，互相矛盾；我们机器上 btd 是否带 `--insecure-no-pairing` 需上机看日志。
2. **是否处于安全模式（PSK）**：机器人有 `ble-psk` 设置码时 btd 自动进入 Noise 握手模式，PIN 流程不适用；我们的机器人是否带设置码未知。
3. **我们机器人的默认 PIN**：取决于有没有标签 EEPROM、是否改过 PIN（`000000` / 序列号后 6 位 / 自定义）。
4. **名字在广播还是扫描响应里**：adv.rs:21 与 configd/src/store.rs:20-25 说法不一致（App 用主动扫描即可规避）。
5. **手机能否看到 / 经由扩展广播双胞胎连接**：上游未验证（app-path-design.md §3.8）。
6. **iPhone 在要求加密时完整走通**（读触发配对 → 加密读成功）：上游只在 Android 上验证过。
7. **镜像是否设置了 `JustWorksRepairing = always`**（手机「忘记设备」后能否重新配对）。
8. **3 次 PIN 错误后手机侧看到的具体现象**（断开 / 服务变更 / 仅通知停止）。
9. **`robot.move` 走 BLE 在 10–20 Hz 下的实际延迟与吞吐**，以及与其它 robotd Prompt 通道请求的相互影响；补丁尚未合入源码。
10. **经 BLE 的 `hello` 到不了 robotd**，因此 `robot.move` 的来源标签为空；是否需要处理。
11. **单独 `robot.enable` 能否把瘫软的机器人带起来**，还是必须先 `robot.init`。
12. **`robot.model`、`update.show`、`robot.vetbook` 回答的实际大小**；`update.show` 病态情况可能超过 64 KiB 客户端缓冲。
13. **`policy.install` / `detector.install` 的实际耗时**（虽在 Prompt 通道，但要下载）。
14. **机器人实际运行的 API 版本**（本文基于 69）。

---

## 11. 本文档写入的方法清单（含 route.rs 行号）

| 方法 | route.rs 行 | | 方法 | route.rs 行 |
|---|---|---|---|---|
| `hello` | 83 | | `robot.enable` | 274 |
| `system.authenticate` | 87 | | `robot.do` | 290 |
| `update.apply` | 96 | | `robot.sound` | 296 |
| `update.check` | 97 | | `robot.volume` | 301 |
| `update.status` | 98 | | `robot.setVolume` | 301 |
| `update.subscribe` | 99 | | `robot.theremin` | 308 |
| `update.log` | 102 | | `robot.laserTrack` | 320 |
| `update.show` | 110 | | `robot.soccer` | 320 |
| `update.listInstalled` | 111 | | `robot.autonomous` | 320 |
| `update.rollback` | 129 | | `robot.flashlight` | 323 |
| `update.select` | 130 | | `robot.mode` | 339 |
| `os.status` | 141 | | `robot.loadPolicy` | 367 |
| `os.check` | 141 | | `pad.bindings` | 378 |
| `os.apply` | 142 | | `pad.bind` | 378 |
| `os.switch` | 142 | | `robot.skills` | 388 |
| `telemetry.status` | 146 | | `robot.setSkill` | 388 |
| `telemetry.set` | 146 | | `robot.removeSkill` | 388 |
| `robot.health` | 149 | | `robot.policies` | 393 |
| `net.status` | 156 | | `robot.model` | 396 |
| `net.scan` | 157 | | `robot.vetbook` | 401 |
| `net.connect` | 174 | | `robot.vetbookNote` | 401 |
| `net.forget` | 175 | | `robot.reloadPolicies` | 406 |
| `system.info` | 178 | | `policy.check` | 417 |
| `system.setName` | 179 | | `policy.search` | 417 |
| `system.services` | 184 | | `policy.fetch` | 431 |
| `system.logs` | 203 | | `policy.install` | 431 |
| `system.reboot` | 208 | | `detector.check` | 435 |
| `pad.status` | 220 | | `detector.install` | 435 |
| `pad.pair` | 221 | | `account.login` | 455 |
| `pad.forget` | 222 | | `account.status` | 455 |
| `robot.move`（**补丁后**；当前在 256 被拒） | 256 | | `account.logout` | 455 |
| | | | `vetbook.share` | 460 |
| | | | `robot.init` | 483 |
| | | | `robot.rebootMotors` | 505 |
| | | | `robot.rest` | 510 |
| | | | `nfc.write` | 558 |
| | | | `nfc.read` | 560 |
| | | | `photo.list` / `photo.get` / `photo.delete` | 567 |
| | | | `photo.take` | 573 |
