# Hardware timestamp API call
# hwtsapicall.ps1 v1 
#
# Script to call the Windows Hardware Timestamp API for a specified network adapter and see its return code,
# designed to help facilitate testing and debugging of hardware timestamp capabilities on network adapters.
#
# Copyright Rob Latour, 2026
# License: MIT
# Website: https://github.com/roblatour/ESP32TimeServer

  
# Usage: ./hwtsapicall <Net Connection ID>
# For example:  ./hwtsapicall "Ethernet"

param(
    [Parameter(Mandatory = $true, Position = 0)]
    [ValidateNotNullOrEmpty()]
    [string]$NetConnectionId
)

$ErrorActionPreference = 'Stop'

$adapters = @(Get-NetAdapter -IncludeHidden -ErrorAction Stop |
    Where-Object { $_.Name -eq $NetConnectionId })
if ($adapters.Count -ne 1) {
    throw "Expected one network adapter with Net Connection ID '$NetConnectionId'; found $($adapters.Count)."
}

$source = @'
using System;
using System.Runtime.InteropServices;

public static class HwtsApi
{
    [StructLayout(LayoutKind.Sequential)]
    public struct NetLuid
    {
        public ulong Value;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct HardwareCapabilities
    {
        [MarshalAs(UnmanagedType.U1)] public bool PtpV2OverUdpIPv4EventMessageReceive;
        [MarshalAs(UnmanagedType.U1)] public bool PtpV2OverUdpIPv4AllMessageReceive;
        [MarshalAs(UnmanagedType.U1)] public bool PtpV2OverUdpIPv4EventMessageTransmit;
        [MarshalAs(UnmanagedType.U1)] public bool PtpV2OverUdpIPv4AllMessageTransmit;
        [MarshalAs(UnmanagedType.U1)] public bool PtpV2OverUdpIPv6EventMessageReceive;
        [MarshalAs(UnmanagedType.U1)] public bool PtpV2OverUdpIPv6AllMessageReceive;
        [MarshalAs(UnmanagedType.U1)] public bool PtpV2OverUdpIPv6EventMessageTransmit;
        [MarshalAs(UnmanagedType.U1)] public bool PtpV2OverUdpIPv6AllMessageTransmit;
        [MarshalAs(UnmanagedType.U1)] public bool AllReceive;
        [MarshalAs(UnmanagedType.U1)] public bool AllTransmit;
        [MarshalAs(UnmanagedType.U1)] public bool TaggedTransmit;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct SoftwareCapabilities
    {
        [MarshalAs(UnmanagedType.U1)] public bool AllReceive;
        [MarshalAs(UnmanagedType.U1)] public bool AllTransmit;
        [MarshalAs(UnmanagedType.U1)] public bool TaggedTransmit;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct TimestampCapabilities
    {
        public ulong HardwareClockFrequencyHz;
        [MarshalAs(UnmanagedType.U1)] public bool SupportsCrossTimestamp;
        public HardwareCapabilities Hardware;
        public SoftwareCapabilities Software;
    }

    [DllImport("iphlpapi.dll", ExactSpelling = true)]
    public static extern uint ConvertInterfaceIndexToLuid(uint interfaceIndex, out NetLuid interfaceLuid);

    [DllImport("iphlpapi.dll", ExactSpelling = true)]
    public static extern uint GetInterfaceActiveTimestampCapabilities(
        ref NetLuid interfaceLuid, out TimestampCapabilities capabilities);
}
'@
Add-Type -TypeDefinition $source -Language CSharp -ErrorAction Stop

$luid = New-Object HwtsApi+NetLuid
$result = [HwtsApi]::ConvertInterfaceIndexToLuid([uint32]$adapters[0].ifIndex, [ref]$luid)
Write-Output "ConvertInterfaceIndexToLuid return code: $result"
if ($result -ne 0) { exit 1 }

$capabilities = New-Object HwtsApi+TimestampCapabilities
$result = [HwtsApi]::GetInterfaceActiveTimestampCapabilities([ref]$luid, [ref]$capabilities)
Write-Output "GetInterfaceActiveTimestampCapabilities return code: $result"
if ($result -ne 0) { exit 1 }

Write-Output "HardwareClockFrequencyHz: $($capabilities.HardwareClockFrequencyHz)"
Write-Output "SupportsCrossTimestamp: $($capabilities.SupportsCrossTimestamp)"
foreach ($field in [HwtsApi+HardwareCapabilities].GetFields()) {
    Write-Output "Hardware.$($field.Name): $($field.GetValue($capabilities.Hardware))"
}
foreach ($field in [HwtsApi+SoftwareCapabilities].GetFields()) {
    Write-Output "Software.$($field.Name): $($field.GetValue($capabilities.Software))"
}
