# Hardware timestamp API call
# hwtstest-2.ps1 v1 
#
# Copyright Rob Latour, 2026
# License: MIT
# Website: https://github.com/roblatour/ESP32TimeServer
#
# Script to inventory wired network adapters and report associated  Windows API return codes related to hardware stamping
# 
# Example error codes that may be reported:
# Error Code	Win32 Constant	    Primary Root Cause
# 50	        ERROR_NOT_SUPPORTED	Hardware or driver lacks the feature entirely.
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
# Run from Windows Powershell command line
# ./hwtstest-2 
# Example:  ./hwtstest-2.ps1
#
# Example output:
# 
# AdapterName            : Ethernet 1 GB
# InterfaceIndex         : 24
# ApiStatus              : Error (2001)
# HardwareClockFreqHz    : 0
# SupportsCrossTimestamp : False
# ActiveHardwareCaps     : None
# 
# AdapterName            : Ethernet 10 GB
# InterfaceIndex         : 17
# ApiStatus              : Error (50)
# HardwareClockFreqHz    : 0
# SupportsCrossTimestamp : False
# ActiveHardwareCaps     : None
# 
# AdapterName            : vEthernet (Default Switch)
# InterfaceIndex         : 29
# ApiStatus              : Error (50)
# HardwareClockFreqHz    : 0
# SupportsCrossTimestamp : False
# ActiveHardwareCaps     : None
# 
# AdapterName            : Ethernet
# InterfaceIndex         : 13
# ApiStatus              : Error (2001)
# HardwareClockFreqHz    : 0
# SupportsCrossTimestamp : False
# ActiveHardwareCaps     : None
# 
# 

$code = @"
using System;
using System.Runtime.InteropServices;

public class TimestampCheckV3 {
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
}
"@

Add-Type -TypeDefinition $code

Get-NetAdapter | Where-Object Status -eq "Up" | ForEach-Object {
    [uint64]$luid = 0
    $luidRes = [TimestampCheckV3]::ConvertInterfaceIndexToLuid([uint32]$_.ifIndex, [ref]$luid)
    
    $caps = New-Object TimestampCheckV3+INTERFACE_TIMESTAMP_CAPABILITIES
    $res = [TimestampCheckV3]::GetInterfaceActiveTimestampCapabilities([ref]$luid, [ref]$caps)
    
    $activeHwCaps = ($caps.HardwareCapabilities.PSObject.Properties | Where-Object Value -eq $true).Name -join ", "
    
    [PSCustomObject]@{
        AdapterName            = $_.Name
        InterfaceIndex         = $_.ifIndex
        ApiStatus              = if ($res -eq 0) { "Success" } else { "Error ($res)" }
        HardwareClockFreqHz    = $caps.HardwareClockFrequencyHz
        SupportsCrossTimestamp = $caps.SupportsCrossTimestamp
        ActiveHardwareCaps     = if ($activeHwCaps) { $activeHwCaps } else { "None" }
    }
} | Format-List
