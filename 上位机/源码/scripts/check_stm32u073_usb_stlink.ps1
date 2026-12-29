param(
    [switch]$UsbRegisters,
    [switch]$ToggleUsbPullup,
    [string]$ProbeElf = "",
    [int]$AdapterSpeed = 950
)

$ErrorActionPreference = "Continue"

if (($AdapterSpeed -lt 50) -or ($AdapterSpeed -gt 4000)) {
    throw "AdapterSpeed must be between 50 and 4000 kHz."
}

function Test-Bit {
    param(
        [uint32]$Value,
        [uint32]$Mask
    )

    if (($Value -band $Mask) -ne 0) {
        return "ON"
    }
    return "off"
}

function Convert-HexWord {
    param([string]$Hex)
    return [Convert]::ToUInt32($Hex, 16)
}

function Get-MdwWords {
    param([object[]]$Lines)

    $words = @()
    $Lines | ForEach-Object {
        $line = $_.ToString()
        if ($line -match '^0x[0-9a-fA-F]+:\s+(.+)$') {
            ($Matches[1] -split '\s+') |
                Where-Object { $_ -match '^[0-9a-fA-F]{8}$' } |
                ForEach-Object { $words += (Convert-HexWord $_) }
        }
    }
    return $words
}

function Get-MdwLineWords {
    param(
        [object[]]$Lines,
        [string]$Address
    )

    $escaped = [regex]::Escape($Address.ToLowerInvariant())
    $line = $Lines |
        ForEach-Object { $_.ToString() } |
        Where-Object { $_.ToLowerInvariant() -match "^$escaped`:" } |
        Select-Object -First 1
    if ($null -eq $line) {
        return @()
    }
    return @(Get-MdwWords @($line))
}

function Get-UsbEndpointTypeName {
    param([uint32]$Value)

    $type = ($Value -shr 9) -band 0x3
    switch ($type) {
        0 { return "bulk" }
        1 { return "control" }
        2 { return "iso" }
        3 { return "interrupt" }
        default { return "unknown" }
    }
}

function Get-UsbEndpointStatusName {
    param([uint32]$Status)

    switch ($Status) {
        0 { return "disabled" }
        1 { return "stall" }
        2 { return "nak" }
        3 { return "valid" }
        default { return "unknown" }
    }
}

function Write-EndpointAndPmaDecode {
    param([object[]]$OpenOcdOutput)

    $endpointWords = @(Get-MdwLineWords $OpenOcdOutput "0x40005c00")
    $pmaWords = @(Get-MdwLineWords $OpenOcdOutput "0x40009800")
    if (($endpointWords.Count -lt 4) -or ($pmaWords.Count -lt 8)) {
        return
    }

    Write-Host ""
    Write-Host "Decoded USB endpoint/PMA state:"
    for ($index = 0; $index -lt 4; ++$index) {
        $endpoint = [uint32]$endpointWords[$index]
        $txbd = [uint32]$pmaWords[$index * 2]
        $rxbd = [uint32]$pmaWords[$index * 2 + 1]
        $epAddr = $endpoint -band 0x0f
        $txStatus = Get-UsbEndpointStatusName (($endpoint -shr 4) -band 0x3)
        $rxStatus = Get-UsbEndpointStatusName (($endpoint -shr 12) -band 0x3)
        $typeName = Get-UsbEndpointTypeName $endpoint
        $txPma = $txbd -band 0xffff
        $txCount = ($txbd -shr 16) -band 0x03ff
        $rxPma = $rxbd -band 0xffff
        $rxCount = ($rxbd -shr 16) -band 0x03ff
        Write-Host ("  CH{0}: EP=0x{1:x}, type={2}, TX={3}, RX={4}, TXBD(addr=0x{5:x4}, count={6}), RXBD(addr=0x{7:x4}, count={8})" -f `
            $index, $epAddr, $typeName, $txStatus, $rxStatus, $txPma, $txCount, $rxPma, $rxCount)
    }
    Write-Host "  Expected PMA addresses: EP0 OUT 0x0020, EP0 IN 0x0060, CDC CMD IN 0x00a0, CDC OUT 0x00c0, CDC IN 0x0100."
}

function Find-ArmTool {
    param([string]$Name)

    $tool = Get-Command $Name -ErrorAction SilentlyContinue
    if ($null -ne $tool) {
        return $tool.Source
    }

    $candidate = Get-ChildItem -Path "$env:APPDATA\xPacks" -Recurse -ErrorAction SilentlyContinue -Filter $Name |
        Select-Object -First 1
    if ($null -ne $candidate) {
        return $candidate.FullName
    }

    return $null
}

function Get-RelevantUsbDevices {
    Get-PnpDevice -PresentOnly |
        Where-Object {
            $_.InstanceId -match 'VID_0483|VID_1366|VID_1A86|PID_3748|PID_374A|PID_374B|PID_374D|PID_374E|PID_374F|PID_3752|PID_5740|PID_DF11|VID_0000' -or
            $_.FriendlyName -match 'STM32|STLink|ST-Link|J-Link|JLink|CH340|DFU|CDC|COM|Unknown USB'
        } |
        Select-Object Status, Class, FriendlyName, InstanceId |
        Sort-Object Class, FriendlyName, InstanceId
}

function Get-UsbDescriptorFailureDevices {
    Get-PnpDevice -PresentOnly |
        Where-Object {
            $_.InstanceId -match '^USB\\VID_0000&PID_0002' -or
            $_.FriendlyName -match 'Device Descriptor Request Failed'
        } |
        Select-Object Status, Class, FriendlyName, InstanceId |
        Sort-Object Class, FriendlyName, InstanceId
}

function Get-PnpPropertyValue {
    param(
        [string]$InstanceId,
        [string]$KeyName
    )

    try {
        $property = Get-PnpDeviceProperty -InstanceId $InstanceId -KeyName $KeyName -ErrorAction Stop
        if ($null -ne $property.Data) {
            return $property.Data
        }
    } catch {
        return $null
    }
    return $null
}

function Write-PnpDevicePropertySummary {
    param([object]$Device)

    $keys = @(
        "DEVPKEY_Device_ProblemCode",
        "DEVPKEY_Device_ProblemStatus",
        "DEVPKEY_Device_LocationInfo",
        "DEVPKEY_Device_Parent",
        "DEVPKEY_Device_LastArrivalDate",
        "DEVPKEY_Device_LastRemovalDate"
    )

    $keys | ForEach-Object {
        $value = Get-PnpPropertyValue -InstanceId $Device.InstanceId -KeyName $_
        if ($null -ne $value) {
            Write-Host ("    {0}: {1}" -f $_, $value)
        }
    }
}

function Write-UsbDescriptorFailureDiagnosis {
    $devices = @(Get-UsbDescriptorFailureDevices)
    if ($devices.Count -eq 0) {
        return
    }

    Write-Host ""
    Write-Host "Windows USB descriptor failure detected:"
    $devices |
        ForEach-Object {
            Write-Host ("  {0} {1} {2} {3}" -f $_.Status, $_.Class, $_.FriendlyName, $_.InstanceId)
            Write-PnpDevicePropertySummary $_
        }
    Write-Host "  Meaning: the host saw USB attach but failed while reading the device descriptor."
    Write-Host "  If the MCU trace shows EP0 queued the 18-byte descriptor, prioritize the EP0 IN return/ACK path."
    Write-Host "  Check D+/D- polarity and continuity, USB-C CC/Rd, GND, ESD/series components, connector soldering, and signal integrity."
}

function Get-HostUsbDeviceKeys {
    Get-PnpDevice -PresentOnly |
        Where-Object {
            $_.InstanceId -match '^(USB|HID)\\' -or
            $_.Class -in @('USB', 'USBDevice', 'Ports')
        } |
        ForEach-Object {
            "{0}|{1}|{2}|{3}" -f $_.Status, $_.Class, $_.FriendlyName, $_.InstanceId
        } |
        Sort-Object
}

$repoRoot = Split-Path -Parent $PSScriptRoot
$openocd = Get-Command openocd.exe -ErrorAction SilentlyContinue
if ($null -eq $openocd) {
    $openocd = Get-ChildItem -Path "$env:LOCALAPPDATA\Microsoft\WinGet\Packages" -Recurse -ErrorAction SilentlyContinue -Filter openocd.exe |
        Select-Object -First 1
}

Write-Host "Present STM32/ST-Link/J-Link/serial USB devices:"
Get-RelevantUsbDevices |
    Format-Table -AutoSize
Write-UsbDescriptorFailureDiagnosis

Write-Host ""
Write-Host "Serial ports:"
Get-PnpDevice -PresentOnly -Class Ports |
    Select-Object Status, FriendlyName, InstanceId |
    Format-Table -AutoSize

if ($null -ne $openocd) {
    $openocdExe = $openocd.Source
    if ([string]::IsNullOrWhiteSpace($openocdExe)) {
        $openocdExe = $openocd.FullName
    }
    $scripts = Join-Path (Split-Path -Parent (Split-Path -Parent $openocdExe)) "openocd\scripts"

    Write-Host ""
    Write-Host "OpenOCD ST-Link/SWD check:"
    Write-Host "  $openocdExe"
    & $openocdExe -s $scripts -f interface/stlink.cfg -c "transport select swd" -f target/stm32u0x.cfg -c "adapter speed $AdapterSpeed" -c "init; targets; flash info 0; shutdown"

    if ($ToggleUsbPullup) {
        Write-Host ""
        Write-Host "USB host-side observation while toggling D+ pull-up:"
        $beforeDevices = @(Get-HostUsbDeviceKeys)

        $toggleOutput = & $openocdExe -s $scripts -f interface/stlink.cfg -c "transport select swd" -f target/stm32u0x.cfg -c "adapter speed $AdapterSpeed" `
            -c "init" `
            -c "halt" `
            -c "mww 0x40005C58 0x00000000" `
            -c "sleep 700" `
            -c "mww 0x40005C58 0x00008000" `
            -c "resume" `
            -c "shutdown" 2>&1

        $toggleOutput | ForEach-Object { $_.ToString() }
        Start-Sleep -Seconds 3

        $afterDevices = @(Get-HostUsbDeviceKeys)
        $changes = @(Compare-Object -ReferenceObject $beforeDevices -DifferenceObject $afterDevices)
        $added = @($changes | Where-Object { $_.SideIndicator -eq '=>' } | Select-Object -ExpandProperty InputObject)
        $removed = @($changes | Where-Object { $_.SideIndicator -eq '<=' } | Select-Object -ExpandProperty InputObject)

        Write-Host ""
        if (($added.Count -eq 0) -and ($removed.Count -eq 0)) {
            Write-Host "No Windows USB device change was observed after toggling the MCU D+ pull-up."
            Write-Host "If BCDR.DPPU is ON too, the remaining fault is before the host USB stack: cable, GND, D+/D-, CC, ESD, resistor, or solder path."
        } else {
            if ($added.Count -gt 0) {
                Write-Host "Added USB devices:"
                $added | ForEach-Object { Write-Host "  + $_" }
            }
            if ($removed.Count -gt 0) {
                Write-Host "Removed USB devices:"
                $removed | ForEach-Object { Write-Host "  - $_" }
            }
        }
    }

    if ($UsbRegisters) {
        if ([string]::IsNullOrWhiteSpace($ProbeElf)) {
            $ProbeElf = Join-Path $repoRoot "..\..\固件\编译产物\stm32u073_cubemx_sensor_node.elf"
        }

        Write-Host ""
        Write-Host "USB peripheral register snapshot after reset/run:"
        $openocdOutput = & $openocdExe -s $scripts -f interface/stlink.cfg -c "transport select swd" -f target/stm32u0x.cfg -c "adapter speed $AdapterSpeed" `
            -c "init" `
            -c "reset run" `
            -c "sleep 2000" `
            -c "halt" `
            -c "mdw 0x40005C00 4" `
            -c "mdw 0x40005C40 8" `
            -c "mdw 0x40009800 8" `
            -c "mdw 0x40007004 1" `
            -c "mdw 0x40021058 1" `
            -c "mdw 0x40021088 1" `
            -c "reg pc" `
            -c "reg xpsr" `
            -c "resume" `
            -c "shutdown" 2>&1

        $openocdOutput | ForEach-Object { $_.ToString() }

        $usbLine = $openocdOutput | ForEach-Object { $_.ToString() } | Where-Object { $_ -match '^0x40005c40:' } | Select-Object -First 1
        $pwrLine = $openocdOutput | ForEach-Object { $_.ToString() } | Where-Object { $_ -match '^0x40007004:' } | Select-Object -First 1
        $rccApbLine = $openocdOutput | ForEach-Object { $_.ToString() } | Where-Object { $_ -match '^0x40021058:' } | Select-Object -First 1
        $rccCciprLine = $openocdOutput | ForEach-Object { $_.ToString() } | Where-Object { $_ -match '^0x40021088:' } | Select-Object -First 1

        if ($usbLine -match '^0x40005c40:\s+(.+)$') {
            $usbWords = ($Matches[1] -split '\s+') | Where-Object { $_ }
            if ($usbWords.Count -ge 7) {
                $cntr = [Convert]::ToUInt32($usbWords[0], 16)
                $istr = [Convert]::ToUInt32($usbWords[1], 16)
                $fnr = [Convert]::ToUInt32($usbWords[2], 16)
                $daddr = [Convert]::ToUInt32($usbWords[3], 16)
                $bcdr = [Convert]::ToUInt32($usbWords[6], 16)

                Write-Host ""
                Write-Host "Decoded USB state:"
                Write-Host ("  CNTR=0x{0:x8}, ISTR=0x{1:x8}, DADDR=0x{2:x8}" -f $cntr, $istr, $daddr)
                Write-Host ("  FNR.RXDP(D+ line)={0}, FNR.RXDM(D- line)={1}" -f (Test-Bit $fnr 0x8000), (Test-Bit $fnr 0x4000))
                Write-Host ("  BCDR.DPPU(D+ pull-up)={0}" -f (Test-Bit $bcdr 0x8000))
                if (($daddr -band 0x7f) -eq 0) {
                    Write-Host "  Host has not assigned a USB address yet; check USB cable/GND/D+/D-/Type-C CC if DPPU is ON."
                }
            }
        }

        Write-EndpointAndPmaDecode $openocdOutput

        if ($pwrLine -match '^0x40007004:\s+([0-9a-fA-F]+)') {
            $pwrCr2 = [Convert]::ToUInt32($Matches[1], 16)
            Write-Host ("  PWR_CR2.USV(VDDUSB valid)={0}" -f (Test-Bit $pwrCr2 0x400))
        }

        if ($rccApbLine -match '^0x40021058:\s+([0-9a-fA-F]+)') {
            $rccApbenr1 = [Convert]::ToUInt32($Matches[1], 16)
            Write-Host ("  RCC_APBENR1.USBEN={0}" -f (Test-Bit $rccApbenr1 0x2000))
        }

        if ($rccCciprLine -match '^0x40021088:\s+([0-9a-fA-F]+)') {
            $rccCcipr = [Convert]::ToUInt32($Matches[1], 16)
            $clk48Sel = ($rccCcipr -shr 26) -band 0x3
            $clockName = @("NONE", "MSI", "PLLQ", "HSI48")[$clk48Sel]
            Write-Host ("  RCC_CCIPR.CLK48SEL={0} ({1})" -f $clk48Sel, $clockName)
        }

        if (Test-Path -LiteralPath $ProbeElf) {
            $nmExe = Find-ArmTool "arm-none-eabi-nm.exe"
            if ($null -ne $nmExe) {
                $symbolLine = & $nmExe -n $ProbeElf |
                    Where-Object { $_ -match '\susb_probe_trace$' } |
                    Select-Object -First 1

                if ($symbolLine -match '^([0-9a-fA-F]+)\s+') {
                    $traceAddress = $Matches[1]
                    Write-Host ""
                    Write-Host "USB probe trace at 0x${traceAddress}:"
                    $traceOutput = & $openocdExe -s $scripts -f interface/stlink.cfg -c "transport select swd" -f target/stm32u0x.cfg -c "adapter speed $AdapterSpeed" `
                        -c "init" `
                        -c "halt" `
                        -c "mdw 0x$traceAddress 29" `
                        -c "resume" `
                        -c "shutdown" 2>&1

                    $traceOutput | ForEach-Object { $_.ToString() }
                    $traceWords = @(Get-MdwWords $traceOutput)

                    if ($traceWords.Count -ge 19) {
                        Write-Host ""
                        Write-Host "Decoded USB probe trace:"
                        Write-Host ("  magic=0x{0:x8}, irq={1}, reset={2}, setup={3}, sof={4}, suspend={5}, wakeup={6}" -f `
                            $traceWords[0], $traceWords[1], $traceWords[2], $traceWords[3], $traceWords[4], $traceWords[5], $traceWords[6])
                        Write-Host ("  esof={0}, ctr={1}, err={2}, l1req={3}" -f `
                            $traceWords[7], $traceWords[8], $traceWords[9], $traceWords[10])
                        Write-Host ("  last_istr_before=0x{0:x8}, last_istr_after=0x{1:x8}, last_chep0=0x{2:x8}, last_chep1=0x{3:x8}" -f `
                            $traceWords[11], $traceWords[12], $traceWords[13], $traceWords[14])
                        Write-Host ("  last_cntr=0x{0:x8}, last_fnr=0x{1:x8}, last_daddr=0x{2:x8}, last_bcdr=0x{3:x8}" -f `
                            $traceWords[15], $traceWords[16], $traceWords[17], $traceWords[18])

                        if ($traceWords.Count -ge 26) {
                            $setup0 = [uint32]$traceWords[19]
                            $setup1 = [uint32]$traceWords[20]
                            $bmRequestType = $setup0 -band 0xff
                            $bRequest = ($setup0 -shr 8) -band 0xff
                            $wValue = ($setup0 -shr 16) -band 0xffff
                            $wIndex = $setup1 -band 0xffff
                            $wLength = ($setup1 -shr 16) -band 0xffff
                            $descriptorType = ($wValue -shr 8) -band 0xff
                            $descriptorIndex = $wValue -band 0xff
                            Write-Host ("  last_setup: bmRequestType=0x{0:x2}, bRequest=0x{1:x2}, wValue=0x{2:x4}, wIndex=0x{3:x4}, wLength={4}" -f `
                                $bmRequestType, $bRequest, $wValue, $wIndex, $wLength)
                            Write-Host ("  descriptor request: type=0x{0:x2}, index={1}" -f $descriptorType, $descriptorIndex)
                            Write-Host ("  last_ep0_tx_length={0}, last_ep0_tx_requested={1}, last_ep0_tx_status={2}, last_ep0_zlp_status={3}, ep0_stall_count={4}" -f `
                                $traceWords[21], $traceWords[22], $traceWords[23], $traceWords[24], $traceWords[25])
                            if ($traceWords.Count -ge 29) {
                                Write-Host ("  ep0_data_in_count={0}, ep0_status_out_prepare_count={1}, last_ep0_status_out_status={2}" -f `
                                    $traceWords[26], $traceWords[27], $traceWords[28])
                            }

                            if (($bRequest -eq 0x06) -and ($descriptorType -eq 0x01) -and ($traceWords[21] -eq 18) -and ($traceWords[23] -eq 0)) {
                                Write-Host "  Device descriptor response was queued successfully on EP0 IN."
                            }
                            if (($traceWords.Count -ge 29) -and ($traceWords[26] -gt 0) -and ($traceWords[27] -gt 0) -and ($traceWords[28] -eq 0)) {
                                Write-Host "  EP0 IN data completed and the OUT status stage was prepared."
                            }
                        }

                        if (($traceWords[2] -eq 0) -and ($traceWords[3] -eq 0) -and ($traceWords[4] -eq 0) -and ($traceWords[8] -eq 0)) {
                            Write-Host "  No USB reset/setup/SOF/CTR observed by the MCU; host enumeration is not reaching PA11/PA12."
                        } elseif (($traceWords[3] -gt 0) -and (($traceWords[17] -band 0x7f) -eq 0)) {
                            Write-Host "  Host SETUP traffic reached the MCU, but enumeration did not reach SET_ADDRESS."
                            Write-Host "  Prioritize USB signal integrity and descriptor handoff: D+/D- polarity/continuity, GND, CC/Rd, ESD/series path, and connector soldering."
                        }
                    }
                }
            }
        }
    }
} else {
    Write-Host ""
    Write-Host "OpenOCD not found. Install with:"
    Write-Host "  winget install --id xpack-dev-tools.openocd-xpack --source winget --scope user --accept-source-agreements --accept-package-agreements"
}

Write-Host ""
Write-Host "Expected USB identities:"
Write-Host "  ST-Link/V2 debug probe: USB\VID_0483&PID_3748 should be OK with WinUSB/STLinkWinUSB."
Write-Host "  STM32 ROM USB DFU: VID_0483 with DFU class, not a COM port."
Write-Host "  Application USB CDC ACM: appears as a new COM port only after CDC firmware is running."
Write-Host ""
Write-Host "Board USB pin reminder:"
Write-Host "  USB D-: PA11 [PA9] / USB_1_N / USB_DM."
Write-Host "  USB D+: PA12 [PA10] / USB_1_P / USB_DP."
Write-Host "  v2.8: PA9 is the debug TX probe point. PA10 is the charge request line (R206 omitted)."


