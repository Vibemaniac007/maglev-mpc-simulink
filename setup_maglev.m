%
%% SETUP_LAB_MAGLEV_PIV
%
% Magnetic Levitation (MAGLEV) Control Lab: 
% Design of a PI Coil Current Control Loop 
% Nested Within a PIV-plus-FeedForward Ball Position Control Loop.
% 
% SETUP_LAB_MAGLEV_PIV sets the MAGLEV system's 
% model parameters accordingly to the user-defined configuration.
% SETUP_LAB_MAGLEV_PIV can also set the both controllers' parameters, 
% accordingly to the user-defined desired specifications.
%
% Copyright (C) 2012 Quanser Consulting Inc.
% Quanser Consulting Inc.
%
%% MAGLEV CONFIGURATION
% Amplifier Gain used: set VoltPAQ gain switch to 3
K_AMP = 3;
% Amplifier (AMP) Type: set to 'VoltPAQ'
AMP_TYPE = 'VoltPAQ';
%
%% CONTROLLER DESIGN
% Type of Controller: set it to 'AUTO', 'MANUAL'  
CONTROLLER_TYPE = 'AUTO';    % controller design: automatic mode
%CONTROLLER_TYPE = 'MANUAL';    % controller design: manual mode
%
% Coil Current Control Loop: percent pvershoot and peak time 
% specifications 
PO_c = 1.5;
tp_c = 0.015;
% Ball Position Control Loop: percent overshoot, settling time, and
% pole location specifications
PO_b = 5;
ts_b = 0.3;
p0 = 30;
%
% at the selected quiescent point of operation:
% Operating Air Gap (m)
xb0 = 6e-3;
% Rising (and Falling) Setpoint Slew Rate (m/s)
XB_REF_RATE = 5e-3;
%
% Specifications of the second-order low-pass filter
% for the ball (differentiated) velocity signal
wcf = 2 * pi * 75;     % filter cutting frequency (rad/s)
zetaf = 0.9;        % filter damping ratio
% Specifications of the first-order low-pass filter
% for the ball position feedback signal
tau_xb = 1 / ( 2 * pi * 80 );     % filter time constant (s)
% first-order low-pass filter specifications 
% used before plotting the command voltage (Vc) and the coil current (Ic)
tau_c = 1 / ( 2 * pi * 10 );     % filter time constant (s)
% Integral anti-windup maximum for the limiter integrator
% in the ball position loop (A)
MAX_XB_WDUP = 1;

%% MAGLEV PARAMETERS
% Set the model parameters accordingly to the user-defined MAGLEV system configuration.
% These parameters are used for model representation and controller design.
[ Lc, Rc, Km, Rs, Mb, Tb, g, K_B, IC_MAX, VMAX_AMP, IMAX_AMP ] = config_maglev( AMP_TYPE );

%% DISPLAY
% if strcmp ( CONTROLLER_TYPE, 'AUTO' )    
%     % Automatically calculate the controller gains for both current and position control loops
%     % from the desired closed-loop pole locations
%     [ Kp_c, Ki_c, Kp_b, Kv_b, Ki_b, Kff_b ] = d_maglev_pi_piv( Lc, Rc, Km, Rs, Mb, g, xb0, PO_c, tp_c, PO_b, ts_b, p0 );    
%     % Display the calculated gains
%     disp( ' ' )
%     disp( 'Current loop - Calculated PI controller gains: ' )
%     disp( [ '   Kp_c = ' num2str( Kp_c ) ' V/A' ] )
%     disp( [ '   Ki_c = ' num2str( Ki_c ) ' V/s/A' ] )
%     disp( 'Position loop - Calculated PIV controller gains: ' )
%     disp( [ '   Kff_b = ' num2str( Kff_b ) ' A/m' ] )
%     disp( [ '   Kp_b = ' num2str( Kp_b ) ' A/m' ] )
%     disp( [ '   Kv_b = ' num2str( Kv_b ) ' A-s/m' ] )
%     disp( [ '   Ki_b = ' num2str( Ki_b ) ' A/s/m' ] )
% elseif strcmp ( CONTROLLER_TYPE, 'MANUAL' )
%     Kp_c = 0; Ki_c = 0;
%     Kp_b = 0; Kv_b = 0; Ki_b = 0;
%     Kff_b = 0;
%     disp( ' ' )
%     disp( 'STATUS: manual mode' ) 
%     disp( '     The model parameters of your MAGLEV system have been set.' )
%     disp( '     You can now design a controller for your system.' )
%     disp( ' ' )
% else
%     error( 'Error: Please set the type of controller that you wish to implement.' )
% end

function [ Lc, Rc, Km, Rs, Mb, Tb, g, K_B, IC_MAX, VMAX_AMP, IMAX_AMP ] = config_maglev( AMP_TYPE )
% from Inch to Meter
K_IN2M = 0.0254;
% Coil Inductance (H)
Lc = 0.4125;
% Coil Resistance (Ohm)
Rc = 10;
% Number Of Turns in the Coil Wire
Nc = 2450;
% Coil Length (m)
lc = 3.25 * K_IN2M; % = 0.0825
% Coil Core Radius (m)
rc = 8e-3;
% Electromagnet Force Constant (N.m^2/A^2)
Km = 6.5308e-5;
% Current Sense Resistance (Ohm)
Rs = 1;
% Ball Mass (kg)
Mb = 0.068;
% Steel Ball Radius (m)
rb = K_IN2M / 2; % = 0.0127
% Steel Ball Travel (m)
Tb = 0.014;
% Gravitational Constant on Earth (m/s^2)
g = 9.81;
% Magnetic Permeability Constant (H/m)
mu0 = 4 * pi * 1e-7;
% Ball Position Sensor Sensitivity (m/V)
% the ball position sensor  voltage is calibrated to go from 0V to +4.95V in 14mm (Tb)
K_B = Tb / 5;
% Set the AMP Maximum Output Voltage (V) and Output Current (A)
% rm: for low values of K_CABLE, VMAX_AMP is limited by VMAX_DAC
if strcmp( AMP_TYPE, 'VoltPAQ' )
    VMAX_AMP = 24;
    IMAX_AMP = 5;
else
    error( 'Error: Set the amplifier type for the Magnetic Levitation experiment.' )
end
% maximum coil current (A)
IC_MAX = 3;
% end of 'setup_maglev_configuration( )'
end