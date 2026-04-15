function cfg = config()
% config — machine-specific paths and serial port for C28DAQ.
%
% This is the ONLY file you need to edit to install C28DAQ on a new machine.
% Update each field for your environment, then run setup.m once.
%
% Fields:
%   DSS_PATH     : absolute path to CCS Debug Server Scripting bin folder.
%                  Contains dss.bat (Windows) or dss.sh (Linux/macOS).
%                  Example: 'C:\ti\ccs1220\ccs\ccs_base\scripting\bin'
%
%   PROJECT_PATH : absolute path to the CCS project folder containing the
%                  built firmware (Debug/C28DAQ.out) and targetConfigs/.
%                  In this repo the CCS project lives in firmware/ — so the
%                  path is the absolute location of that subfolder.
%                  Example: 'C:\Users\you\workspace_v12\C28DAQ\firmware'
%
%   COM_PORT     : serial port the LaunchPad's XDS100v2 enumerates as.
%                  Windows: 'COM3', 'COM8', etc.   Linux: '/dev/ttyUSB0'.
%                  In Windows Device Manager, look under "Ports (COM & LPT)"
%                  for "XDS100 Class USB Serial Port".
%
%   BAUD_RATE    : must match UART_BAUD_RATE in uart_driver.h. Leave at
%                  115200 unless you've changed both ends.

cfg.DSS_PATH     = 'C:\ti\ccs1220\ccs\ccs_base\scripting\bin';
cfg.PROJECT_PATH = 'C:\Users\ethan\workspace_v12\C28DAQ\firmware';
cfg.COM_PORT     = 'COM8';
cfg.BAUD_RATE    = 115200;

end
