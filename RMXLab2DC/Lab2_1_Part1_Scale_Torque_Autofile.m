%% ========================================================================
%  FRA271 - Lab 2.1: DC Motor (Part 1 - Scale Torque & H-Bridge Auto Logger)
%  รับค่าน้ำหนักจากตาชั่งดิจิทัลแบบ Interactive Loop + บันทึกข้อมูล Simulink
%  (แก้ไข: รองรับ Locked Anti-Phase โดยแปลง duty ให้ 50% = หยุด)
% =========================================================================
clear; clc;

%% 1. ตั้งค่า Path และพารามิเตอร์ (แก้ไข Path ตรงนี้ได้ทันที)
baseDir     = 'C:\RMXLab2DC\ResultPart1Scaletorque';   % โฟลเดอร์หลักสำหรับเก็บข้อมูล
modelPath   = 'C:\RMXLab2DC\Model\MotorXploer.slx';    % <-- Path ไฟล์ MotorXploer
comPort     = 'COM3';
baudRate    = '2000000';

% ค่าคงที่ทางกายภาพและเซนเซอร์
r_arm       = 0.132;        % ระยะแขนโมเมนต์ 13.2 cm = 0.132 m
g           = 9.81;         % ความเร่งโน้มถ่วง (m/s^2)
V_supply    = 12.0;         % แรงดันไฟเลี้ยงมอเตอร์ (V) จาก Step-Down 12V
adc_zero_I  = 2595;         % ค่า ADC ดิบของ Current (PA1) ตอน 0 A
V_ref       = 3.3;          % แรงดันอ้างอิง ADC ของ STM32G474RE (V)
adc_max     = 4095;         % ความละเอียด 12-bit ADC
sens_WCS    = 0.066;        % Sensitivity ของ WCS1700 (V/A)

% กำหนดเงื่อนไขการทดลอง
numRuns     = 3;                                  % จำนวนรอบการทดลองซ้ำ
pwm_list    = [0, 16384, 32768, 49151, 65535];    % 0%, 25%, 50%, 75%, 100% (ขนาดแรงดันที่ต้องการ)
freq_const  = 2000;         % ความถี่ PWM คงที่ (Hz)
sampleTime  = 3.0;          % เวลาบันทึกต่อ 1 จุด (วินาที)
idleTime    = 0.3;          % เวลารันสั้น ๆ เพื่อส่งคำสั่งหยุดไปที่บอร์ด (วินาที)

% ---- ค่าสำหรับโหมด Locked Anti-Phase ----
% LAP: V_motor = V_supply*(2D-1) -> D = 50% คือหยุด
lap_center  = 32768;        % ค่า PWM ที่มอเตอร์หยุดจริง (ปรับได้ถ้าวัดแล้วไม่ใช่ 0 g)
lap_dir     = -1;           % -1: ไล่จาก 50% ลงไป 0% (ทิศที่กดตาชั่งจากผลทดลอง)
                            % +1: ไล่จาก 50% ขึ้นไป 100% (ใช้ถ้ามอเตอร์หมุนผิดทิศ)

%% 2. สร้างโฟลเดอร์หลัก และสร้าง Session ใหม่แยกขาดจากข้อมูลเก่า
subFolders = {'Part1_Scale_Torque', 'Part2_Auto_Sweep_FFT', 'Final_Results_Graphs'};
for i = 1:length(subFolders)
    targetDir = fullfile(baseDir, subFolders{i});
    if ~exist(targetDir, 'dir')
        mkdir(targetDir);
    end
end
part1Root = fullfile(baseDir, 'Part1_Scale_Torque');

sessionNum = 1;
while exist(fullfile(part1Root, sprintf('Session_%02d', sessionNum)), 'dir')
    sessionNum = sessionNum + 1;
end
sessionName = sprintf('Session_%02d', sessionNum);
part1Dir    = fullfile(part1Root, sessionName);
mkdir(part1Dir);

save(fullfile(part1Root, 'Latest_Session_Info.mat'), 'sessionName', 'part1Dir');

%% 3. โหลดและตั้งค่า Simulink Model
[~, modelName, ~] = fileparts(modelPath);
if ~bdIsLoaded(modelName)
    load_system(modelPath);
end

serialSetupBlk = find_system(modelName, 'MaskType', 'amg_usbconverter_n_connect');
if ~isempty(serialSetupBlk)
    set_param(serialSetupBlk{1}, 'Port', comPort, 'BaudRate', baudRate);
end
set_param(modelName, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
          'StopTime', num2str(sampleTime));

logSignals = {'Motor Angular Velocity', 'Current (PA1)', 'PWM Range (echo)'};
lines = find_system(modelName, 'FindAll', 'on', 'Type', 'line');
for k = 1:length(lines)
    sigName = get_param(lines(k), 'Name');
    if ismember(sigName, logSignals)
        srcPort = get_param(lines(k), 'SrcPortHandle');
        if srcPort ~= -1
            set_param(srcPort, 'DataLogging', 'on');
        end
    end
end
set_param(modelName, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');

%% 4. Loop การเก็บข้อมูล + กรอกค่าน้ำหนักจากตาชั่ง
fprintf('====================================================\n');
fprintf('เริ่มการทดลอง Part 1 [%s] (R = %.3f m)\n', sessionName, r_arm);
fprintf('โฟลเดอร์เก็บข้อมูล: %s\n', part1Dir);
fprintf('คำแนะนำ: วางก้านสัมผัสตาชั่งและกด Tare (0.00 g) ก่อนเริ่ม\n');
fprintf('====================================================\n');

hBridgeModes = {'SignMagnitude', 'LockedAntiPhase'};

for mIdx = 1:length(hBridgeModes)
    modeName = hBridgeModes{mIdx};
    isLAP    = strcmp(modeName, 'LockedAntiPhase');

    if isLAP
        pwmIdle = lap_center;
        fprintf('\n>>> เปลี่ยนเป็นโหมด [ LockedAntiPhase ] <<<\n');
        fprintf('    1) ถอด Adapter 24V (ตัดไฟมอเตอร์) ก่อนย้ายสาย\n');
        fprintf('    2) PWM ของ Cytron -> 3.3V | DIR ของ Cytron -> PC7 | PC6 ปล่อยลอย | GND -> GND\n');
        input('    เมื่อย้ายสายเสร็จ (ยังไม่เสียบไฟ 24V) กด Enter เพื่อส่งคำสั่งหยุด (50%)... ');
        sendIdle(modelName, pwmIdle, freq_const, idleTime, sampleTime);
        input('    เสียบ Adapter 24V แล้วตรวจว่ามอเตอร์นิ่ง ตาชั่งอ่าน ~0 g แล้วกด Enter... ');
    else
        pwmIdle = 0;
        fprintf('\n>>> กรุณาตั้งสายบน Cytron MDD20A เป็นโหมด: [ SignMagnitude ] <<<\n');
        fprintf('    PWM ของ Cytron -> PC7 | DIR ของ Cytron -> PC6 | GND -> GND\n');
        input('เมื่อปรับโหมดเรียบร้อยแล้ว กด Enter เพื่อเริ่มเก็บข้อมูล... ');
        sendIdle(modelName, pwmIdle, freq_const, idleTime, sampleTime);
    end

    for runIdx = 1:numRuns
        runFolder = fullfile(part1Dir, modeName, sprintf('Run_%d', runIdx));
        if ~exist(runFolder, 'dir')
            mkdir(runFolder);
        end

        summaryTable = [];

        for pIdx = 1:length(pwm_list)
            pwmVal  = pwm_list(pIdx);
            dutyPct = (pwmVal / 65535) * 100;       % ขนาดแรงดันที่ต้องการ (effective duty)
            fileName = fullfile(runFolder, sprintf('Duty_%03d_pct.mat', round(dutyPct)));

            % ---- แปลงค่า PWM ตามโหมด H-Bridge ----
            if isLAP
                pwmCmd = round(lap_center + lap_dir * (dutyPct/100) * (65535/2));
                pwmCmd = min(max(pwmCmd, 0), 65535);
            else
                pwmCmd = pwmVal;
            end

            % ล้างข้อมูลค้างใน Workspace และ Data Inspector ก่อนรันจุดใหม่
            clear simOut logs omega_ts curr_ts;
            Simulink.sdi.clear;

            set_param(modelName, 'StopTime', num2str(sampleTime));
            set_param([modelName '/PWM Range'], 'Value', num2str(pwmCmd));
            set_param([modelName '/Motor Frequency'], 'Value', num2str(freq_const));

            fprintf('\n[%s | %s | Run %d/%d] Duty(effective) = %.0f%% (PWM cmd = %d)...\n', ...
                    sessionName, modeName, runIdx, numRuns, dutyPct, pwmCmd);

            simOut = sim(modelName);

            % กรอกค่าน้ำหนัก (อ่านขณะที่มอเตอร์ยังกดตาชั่งอยู่)
            while true
                weight_g = input(sprintf('   >> กรอกค่าน้ำหนักที่อ่านได้บนตาชั่ง (กรัม) สำหรับ Duty %.0f%%: ', dutyPct));
                if isnumeric(weight_g) && isscalar(weight_g) && ~isnan(weight_g)
                    break;
                end
                fprintf('   ! กรุณากรอกเป็นตัวเลขเท่านั้น (เช่น 125.5)\n');
            end

            % ส่งคำสั่งหยุดตามโหมด (SM = 0, LAP = 50%)
            sendIdle(modelName, pwmIdle, freq_const, idleTime, sampleTime);

            logs     = simOut.logsout;
            omega_ts = logs.getElement('Motor Angular Velocity').Values;
            curr_ts  = logs.getElement('Current (PA1)').Values;

            t_vec     = omega_ts.Time;
            omega_raw = double(omega_ts.Data);
            adc_I_raw = double(curr_ts.Data);

            % แปลงหน่วยทางกายภาพ (Signal Conditioning)
            V_curr    = (adc_I_raw - adc_zero_I) * (V_ref / adc_max);
            I_signed  = V_curr / sens_WCS;          % กระแสมีเครื่องหมาย (A)
            I_amp     = abs(I_signed);              % ขนาดกระแสรายจุด (A)
            F_newton  = (abs(weight_g) / 1000) * g; % แรงกด (N)
            Torque_Nm = F_newton * r_arm;           % แรงบิด (Nm)

            idxSS     = round(length(t_vec)*0.5):length(t_vec);
            omega_avg = mean(omega_raw(idxSS));
            I_avg     = abs(mean(I_signed(idxSS))); % กระแสเฉลี่ยจริง (ไม่ใช้ mean(abs) เพราะ LAP กระแสสลับทิศ)
            V_eff     = V_supply * (dutyPct / 100); % ใช้ได้ทั้ง SM และ LAP หลังแปลงค่าแล้ว
            P_in      = V_eff * I_avg;
            P_out     = Torque_Nm * abs(omega_avg);
            Eff_pct   = 0;
            if P_in > 0
                Eff_pct = (P_out / P_in) * 100;
            end

            save(fileName, 't_vec', 'omega_raw', 'adc_I_raw', 'I_signed', 'I_amp', ...
                 'weight_g', 'F_newton', 'Torque_Nm', 'r_arm', 'omega_avg', 'I_avg', ...
                 'P_in', 'P_out', 'Eff_pct', 'dutyPct', 'pwmVal', 'pwmCmd', 'modeName', 'runIdx');

            fprintf('   -> บันทึกสำเร็จ: F = %.3f N | Torque = %.4f Nm | I = %.3f A | w = %.2f rad/s\n', ...
                    F_newton, Torque_Nm, I_avg, omega_avg);

            summaryTable = [summaryTable; dutyPct, weight_g, F_newton, Torque_Nm, omega_avg, I_avg, P_in, P_out, Eff_pct]; %#ok<AGROW>
        end

        if ~isempty(summaryTable)
            T_run = array2table(summaryTable, 'VariableNames', ...
                {'Duty_pct', 'Weight_g', 'Force_N', 'Torque_Nm', 'Omega_rad_s', 'Current_A', 'Pin_W', 'Pout_W', 'Efficiency_pct'});
            save(fullfile(runFolder, 'Summary_Run.mat'), 'T_run');
        end
    end

    % จบโหมด LAP: เตือนก่อนย้ายสายกลับ
    if isLAP
        fprintf('\n! จบโหมด LAP: ถอด Adapter 24V ก่อนย้ายสายกลับเป็น Sign-Magnitude\n');
    end
end

set_param(modelName, 'StopTime', num2str(sampleTime));
fprintf('\n=== เสร็จสิ้นการเก็บข้อมูล Part 1 [%s] ทั้งหมด! ===\n', sessionName);

%% ===== Local Function =====
function sendIdle(modelName, pwmIdle, freq, idleTime, sampleTime)
% รัน Simulink สั้น ๆ เพื่อส่งคำสั่งหยุดไปที่บอร์ดจริง
% (set_param อย่างเดียวไม่ส่งค่าไปที่บอร์ด ถ้าไม่ได้รัน sim)
    set_param([modelName '/PWM Range'], 'Value', num2str(pwmIdle));
    set_param([modelName '/Motor Frequency'], 'Value', num2str(freq));
    set_param(modelName, 'StopTime', num2str(idleTime));
    sim(modelName);
    set_param(modelName, 'StopTime', num2str(sampleTime));
end
