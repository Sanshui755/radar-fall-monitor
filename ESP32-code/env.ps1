# ESP-IDF 环境激活脚本（elder-fall-node）
# 用法：在仓库根目录或 ESP32-code 下执行  . .\ESP32-code\env.ps1
# 说明：本机 EIM 安装把 Python venv 放在 C:\Espressif\tools\python\v6.1\venv，
#       而 cmake/ninja/xtensa 工具链实际在 F:\.esp-idf\tools，export.ps1 因路径不一致无法工作，
#       故此处显式拼出可用的环境，避免依赖 export.ps1。

$env:PYTHONUTF8           = '1'   # 本机控制台为 GBK，不加此变量 idf.py 启动即报 Unicode 错误
$env:IDF_PATH             = 'F:\.esp-idf\.espressif\v6.1\esp-idf'
$env:IDF_TOOLS_PATH       = 'C:\Espressif\tools'
$env:IDF_PYTHON_ENV_PATH  = 'C:\Espressif\tools\python\v6.1\venv'
$env:ESP_IDF_VERSION      = '6.1.0'   # 不设置时组件管理器 Version.coerce(None) 会抛 TypeError

$idfPy       = Join-Path $env:IDF_PYTHON_ENV_PATH 'Scripts\python.exe'
$idfPyScript = Join-Path $env:IDF_PATH 'tools\idf.py'

$toolPaths = @(
    (Join-Path $env:IDF_PYTHON_ENV_PATH 'Scripts'),
    'F:\.esp-idf\tools\cmake\4.0.3\bin',
    'F:\.esp-idf\tools\ninja\1.12.1',
    # 注意：本机同时存在 esp-14.2.0_20260121 与 esp-15.2.0_20251204，v6.1 只接受 15.2.0
    'F:\.esp-idf\tools\xtensa-esp-elf\esp-15.2.0_20251204\xtensa-esp-elf\bin'
)
$env:PATH = ($toolPaths -join ';') + ';' + $env:PATH

# 用包装函数代替 idf.py 命令，调用方式与官方一致：idf.py build / idf.py -p COM5 flash monitor
function idf.py { & $script:idfPy $script:idfPyScript @args }

Write-Host "ESP-IDF v6.1 环境已激活（idf.py 可用，工程：ESP32-code\elder-fall-node）" -ForegroundColor Green
