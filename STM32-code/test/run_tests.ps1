# run_tests.ps1 - build and run host unit tests for the pure-logic STM32 modules.
#
# Why host tests: sl_frame, fall_sm and link_pending are plain C with no HAL
# dependency, so MinGW gcc compiles them on the PC and we assert byte-by-byte
# instead of waiting for a board. Same idea as ESP32-code/elder-fall-node/test/sl_test.c.
#
# test_cross_link additionally links BOTH firmwares' codecs together to prove they
# agree on the wire format. The ESP32 side is compiled with its sl_* symbols
# renamed by -D, because both headers define the same names and cannot share a
# translation unit. esp_shim.c is the only bridge (see esp_shim.h).
#
# Usage: powershell -ExecutionPolicy Bypass -File STM32-code/test/run_tests.ps1
# Keep this file ASCII-only (no CJK comments) on purpose.

$ErrorActionPreference = 'Stop'

$gcc = 'F:\Mingw64\mingw64\bin\gcc.exe'
if (-not (Test-Path $gcc)) {
    $cmd = Get-Command gcc -ErrorAction SilentlyContinue
    if ($cmd) { $gcc = $cmd.Source }
}
if (-not $gcc) {
    Write-Error 'gcc not found (expected F:\Mingw64\mingw64\bin\gcc.exe or gcc on PATH)'
    exit 1
}

$testDir  = Split-Path -Parent $MyInvocation.MyCommand.Path
$root     = Split-Path -Parent $testDir
$src      = Join-Path $root 'STM32_code\Core\Src'
$inc      = Join-Path $root 'STM32_code\Core\Inc'
$espMain  = Join-Path (Split-Path -Parent $root) 'ESP32-code\elder-fall-node\main'
$outDir   = Join-Path $testDir 'build'
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

$script:failed = 0

$commonArgs = @('-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-g')

function Invoke-Case {
    param([string]$Name, [string[]]$Sources, [string[]]$ExtraArgs = @())
    $exe = Join-Path $outDir ($Name + '.exe')
    $argv = $commonArgs + $ExtraArgs + $Sources + @('-o', $exe)
    Write-Host ('--- build ' + $Name + ' ---')
    & $gcc @argv
    if ($LASTEXITCODE -ne 0) {
        Write-Host ('BUILD FAILED: ' + $Name)
        $script:failed = 1
        return
    }
    & $exe
    if ($LASTEXITCODE -ne 0) {
        Write-Host ('TEST FAILED: ' + $Name)
        $script:failed = 1
    }
}

$frameSources = @((Join-Path $src 'sl_frame.c'), (Join-Path $testDir 'test_sl_frame.c'))
Invoke-Case 'test_sl_frame' $frameSources @('-I', $inc)

$smSources = @((Join-Path $src 'fall_sm.c'), (Join-Path $testDir 'test_fall_sm.c'))
Invoke-Case 'test_fall_sm' $smSources @('-I', $inc)

$lpSources = @((Join-Path $src 'sl_frame.c'), (Join-Path $src 'link_pending.c'), (Join-Path $testDir 'test_link_pending.c'))
Invoke-Case 'test_link_pending' $lpSources @('-I', $inc)

# --- cross-link test: STM32 codec + ESP32 codec in one binary -----------------
#
# The ESP32 sources keep their real include graph; only their exported names are
# rewritten so the linker does not see two sl_encode etc. Everything the test
# touches goes through esp_shim.c.
$espDefs = @(
    '-Dsl_decoder_init=esp_sl_decoder_init',
    '-Dsl_decoder_reset_stats=esp_sl_decoder_reset_stats',
    '-Dsl_decoder_reset_state=esp_sl_decoder_reset_state',
    '-Dsl_feed=esp_sl_feed',
    '-Dsl_decoder_check_timeout=esp_sl_decoder_check_timeout',
    '-Dsl_replay_begin=esp_sl_replay_begin',
    '-Dsl_replay_pump=esp_sl_replay_pump',
    '-Dsl_replay_pending=esp_sl_replay_pending',
    '-Dsl_crc16_modbus=esp_sl_crc16_modbus',
    '-Dsl_crc16_continue=esp_sl_crc16_continue',
    '-Dsl_encode_ex=esp_sl_encode_ex',
    '-Dsl_encode=esp_sl_encode',
    '-Dsl_encode_set_next_seq=esp_sl_encode_set_next_seq',
    '-Dsl_encode_next_seq=esp_sl_encode_next_seq',
    '-Dsl_get_u16_le=esp_sl_get_u16_le',
    '-Dsl_get_u32_le=esp_sl_get_u32_le',
    '-Dsl_get_f32_le=esp_sl_get_f32_le',
    '-Dsl_put_u16_le=esp_sl_put_u16_le',
    '-Dsl_put_u32_le=esp_sl_put_u32_le',
    '-Dsl_put_f32_le=esp_sl_put_f32_le',
    '-Dsl_cmd_name=esp_sl_cmd_name',
    '-Dsl_app_init=esp_sl_app_init',
    '-Dsl_app_on_frame=esp_sl_app_on_frame',
    '-Dsl_app_on_rx_error=esp_sl_app_on_rx_error',
    '-Dsl_app_on_tick=esp_sl_app_on_tick',
    '-Dsl_app_take_tx=esp_sl_app_take_tx',
    '-Dsl_app_send_cancel=esp_sl_app_send_cancel',
    '-Dsl_app_send_announce=esp_sl_app_send_announce',
    '-Dsl_app_send_radar_status=esp_sl_app_send_radar_status',
    '-Dsl_cmd_needs_ack=esp_sl_cmd_needs_ack',
    '-Dsl_event_name=esp_sl_event_name'
)

$espSources = @(
    (Join-Path $espMain 'stm32_link.c'),
    (Join-Path $espMain 'stm32_app.c'),
    (Join-Path $testDir 'esp_shim.c')
)
$crossSources = @((Join-Path $src 'sl_frame.c'), (Join-Path $testDir 'test_cross_link.c')) + $espSources
# esp_shim.c must see the ORIGINAL names, so it is compiled in its own step.
$espObjs = @()
foreach ($f in @((Join-Path $espMain 'stm32_link.c'), (Join-Path $espMain 'stm32_app.c'))) {
    $obj = Join-Path $outDir ((Split-Path -Leaf $f) + '.o')
    $argv = $commonArgs + $espDefs + @('-I', $inc, '-I', $espMain, '-c', $f, '-o', $obj)
    Write-Host ('--- build ' + (Split-Path -Leaf $f) + ' (ESP32 side) ---')
    & $gcc @argv
    if ($LASTEXITCODE -ne 0) {
        Write-Host ('BUILD FAILED: ' + (Split-Path -Leaf $f))
        $script:failed = 1
    }
    $espObjs += $obj
}
$shimObj = Join-Path $outDir 'esp_shim.o'
# The shim must use the SAME renamed symbols, otherwise it would reference the
# original sl_* names that the two ESP32 objects no longer export.
& $gcc @($commonArgs + $espDefs + @('-I', $inc, '-I', $espMain, '-c', (Join-Path $testDir 'esp_shim.c'), '-o', $shimObj))
if ($LASTEXITCODE -ne 0) {
    Write-Host 'BUILD FAILED: esp_shim.c'
    $script:failed = 1
}

$crossAll = @((Join-Path $src 'sl_frame.c'), (Join-Path $src 'link_pending.c'), (Join-Path $testDir 'test_cross_link.c'), $shimObj) + $espObjs
Invoke-Case 'test_cross_link' $crossAll @('-I', $inc, '-I', $espMain, '-I', $testDir)

# --- end-to-end (software in the loop): STM32 state machine -> MQTT JSON ---
#
# This links the STM32 decision/encoder with the ESP32 uplink/payload code so one
# event is driven through the real chain on the PC. The ESP32 uplink modules
# (uplink/app_json/app_time/cache_store/event_id) are pure logic and contain no
# sl_* symbol, so they do NOT need the rename list; only esp_shim.c and the two
# link files do, and those objects are reused from the cross-link section above.
$e2eEspSources = @(
    (Join-Path $espMain 'uplink.c'),
    (Join-Path $espMain 'app_json.c'),
    (Join-Path $espMain 'app_time.c'),
    (Join-Path $espMain 'cache_store.c'),
    (Join-Path $espMain 'event_id.c')
)
$e2eEspObjs = @()
foreach ($f in $e2eEspSources) {
    $obj = Join-Path $outDir ((Split-Path -Leaf $f) + '.e2e.o')
    $argv = $commonArgs + @('-DUPLINK_HOST_TEST', '-I', $espMain, '-c', $f, '-o', $obj)
    Write-Host ('--- build ' + (Split-Path -Leaf $f) + ' (uplink, host) ---')
    & $gcc @argv
    if ($LASTEXITCODE -ne 0) {
        Write-Host ('BUILD FAILED: ' + (Split-Path -Leaf $f))
        $script:failed = 1
    }
    $e2eEspObjs += $obj
}
$uplinkShimObj = Join-Path $outDir 'esp_uplink_shim.o'
& $gcc @($commonArgs + @('-I', $espMain, '-I', $testDir, '-c', (Join-Path $testDir 'esp_uplink_shim.c'), '-o', $uplinkShimObj))
if ($LASTEXITCODE -ne 0) {
    Write-Host 'BUILD FAILED: esp_uplink_shim.c'
    $script:failed = 1
}
$e2eAll = @((Join-Path $src 'sl_frame.c'), (Join-Path $src 'fall_sm.c'),
            (Join-Path $testDir 'test_e2e_stack.c'), $shimObj) + $espObjs + $e2eEspObjs + @($uplinkShimObj)
Invoke-Case 'test_e2e_stack' $e2eAll @('-I', $inc, '-I', $espMain, '-I', $testDir, '-lm')

# --- live-broker harness binary -----------------------------------------------
#
# test_e2e_live.exe prints the exact payloads the firmware would publish, one
# JSON line each. backend/tools/e2e-firmware-live.mjs forwards those lines to the
# local broker and then asserts what the backend stored, which is the only way to
# check ingest.js validation and QoS 1 dedup with real infrastructure.
$liveExe = Join-Path $outDir 'test_e2e_live.exe'
$liveSources = @((Join-Path $testDir 'test_e2e_live.c'), $shimObj) + $espObjs + $e2eEspObjs + @($uplinkShimObj)
$liveArgv = $commonArgs + @('-I', $inc, '-I', $espMain, '-I', $testDir) + $liveSources + @('-o', $liveExe, '-lm')
Write-Host '--- build test_e2e_live ---'
& $gcc @liveArgv
if ($LASTEXITCODE -ne 0) {
    Write-Host 'BUILD FAILED: test_e2e_live'
    $script:failed = 1
} else {
    & $liveExe -q
    if ($LASTEXITCODE -ne 0) {
        Write-Host 'SELF CHECK FAILED: test_e2e_live'
        $script:failed = 1
    }
}

if ($script:failed -eq 0) { Write-Host 'ALL HOST TESTS PASSED' } else { Write-Host 'SOME HOST TESTS FAILED' }
exit $script:failed