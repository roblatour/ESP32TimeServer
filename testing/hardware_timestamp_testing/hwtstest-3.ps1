# Hardware timestamp API call
# hwtstest-3.ps1 v1.1
#
# Copyright Rob Latour, 2026
# License: MIT
# Website: https://github.com/roblatour/ESP32TimeServer
#
# Script to report Windows hardware timestamp API return codes and driver info for a specified network adapter.
# 
# Example error codes that may be reported:
# Error Code	Win32 Constant	    Primary Root Cause
# 2001	        ERROR_BAD_DRIVER	Driver reported malformed or conflicting capability flags.
#
# For a full list of error codes, please see the following:
#
# https://learn.microsoft.com/en-us/windows/win32/debug/system-error-codes--0-499-
# https://learn.microsoft.com/en-us/windows/win32/debug/system-error-codes--500-999-
# https://learn.microsoft.com/en-us/windows/win32/debug/system-error-codes--1000-1299-
# https://learn.microsoft.com/en-us/windows/win32/debug/system-error-codes--1300-1699-
# https://learn.microsoft.com/en-us/windows/win32/debug/system-error-codes--1700-3999-
# https://learn.microsoft.com/en-us/windows/win32/debug/system-error-codes--4000-5999-
# https://learn.microsoft.com/en-us/windows/win32/debug/system-error-codes--6000-8199-
# https://learn.microsoft.com/en-us/windows/win32/debug/system-error-codes--6000-8199-
# https://learn.microsoft.com/en-us/windows/win32/debug/system-error-codes--8200-8999-
# https://learn.microsoft.com/en-us/windows/win32/debug/system-error-codes--9000-11999-
# https://learn.microsoft.com/en-us/windows/win32/debug/system-error-codes--12000-15999-
#  
# Usage:
# Run from Windows PowerShell command line with a quoted Net Connection ID.
# ./hwtstest-3.ps1 "<Net Connection ID>"
# Example: ./hwtstest-3.ps1 "Ethernet"
#
# Example output for "Ethernet 2":
# 
# AdapterName          : Ethernet 2
# DriverDescription    : Intel(R) Ethernet Server Adapter I210-T1
# DriverVersion        : 14.1.28.0
# SupportedApiStatus   : Success (0)
# SupportedClockFreqHz : 125000000
# ActiveApiStatus      : Error (2001)
# ActiveClockFreqHz    : 0
# 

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

$code = @"
using System;
using System.Runtime.InteropServices;

public class TimestampCheckV4 {
    [StructLayout(LayoutKind.Sequential)]
    public struct INTERFACE_HARDWARE_TIMESTAMP_CAPABILITIES {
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
    public struct INTERFACE_SOFTWARE_TIMESTAMP_CAPABILITIES {
        [MarshalAs(UnmanagedType.U1)] public bool AllReceive;
        [MarshalAs(UnmanagedType.U1)] public bool AllTransmit;
        [MarshalAs(UnmanagedType.U1)] public bool TaggedTransmit;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct INTERFACE_TIMESTAMP_CAPABILITIES {
        public ulong HardwareClockFrequencyHz;
        [MarshalAs(UnmanagedType.U1)] public bool SupportsCrossTimestamp;
        public INTERFACE_HARDWARE_TIMESTAMP_CAPABILITIES HardwareCapabilities;
        public INTERFACE_SOFTWARE_TIMESTAMP_CAPABILITIES SoftwareCapabilities;
    }

    [DllImport("iphlpapi.dll")]
    public static extern uint ConvertInterfaceIndexToLuid(uint InterfaceIndex, out ulong InterfaceLuid);

    [DllImport("iphlpapi.dll")]
    public static extern uint GetInterfaceActiveTimestampCapabilities(ref ulong InterfaceLuid, ref INTERFACE_TIMESTAMP_CAPABILITIES TimestampCapabilites);

    [DllImport("iphlpapi.dll")]
    public static extern uint GetInterfaceSupportedTimestampCapabilities(ref ulong InterfaceLuid, ref INTERFACE_TIMESTAMP_CAPABILITIES TimestampCapabilites);
}
"@

if (-not ('TimestampCheckV4' -as [type])) {
    Add-Type -TypeDefinition $code -ErrorAction Stop
}

$adapter = $adapters[0]
[uint64]$luid = 0
[void][TimestampCheckV4]::ConvertInterfaceIndexToLuid([uint32]$adapter.ifIndex, [ref]$luid)

$suppCaps = New-Object TimestampCheckV4+INTERFACE_TIMESTAMP_CAPABILITIES
$suppRes = [TimestampCheckV4]::GetInterfaceSupportedTimestampCapabilities([ref]$luid, [ref]$suppCaps)

$actCaps = New-Object TimestampCheckV4+INTERFACE_TIMESTAMP_CAPABILITIES
$actRes = [TimestampCheckV4]::GetInterfaceActiveTimestampCapabilities([ref]$luid, [ref]$actCaps)

[PSCustomObject]@{
    AdapterName          = $adapter.Name
    DriverDescription    = $adapter.InterfaceDescription
    DriverVersion        = $adapter.DriverVersion
    SupportedApiStatus   = if ($suppRes -eq 0) { "Success (0)" } else { "Error ($suppRes)" }
    SupportedClockFreqHz = $suppCaps.HardwareClockFrequencyHz
    ActiveApiStatus      = if ($actRes -eq 0) { "Success (0)" } else { "Error ($actRes)" }
    ActiveClockFreqHz    = $actCaps.HardwareClockFrequencyHz
} | Format-List
