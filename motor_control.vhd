-- ============================================================================
-- File: motor_control.vhd
-- Target: Digilent Nexys A7 (Artix-7 FPGA, 100 MHz system clock)
-- Course: Digital System Design Lab (May 2026)
-- Description: Closed-loop DC motor speed regulation with IR slot feedback,
--   PID control, 20 kHz PWM output, 8-digit 7-segment readout, and UART TX.
-- ============================================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Captures asynchronous sensor edges into the system clock domain
entity sensor_sync is
    generic (
        STAGES : positive := 2
    );
    port (
        clk      : in  std_logic;
        rst      : in  std_logic;
        async_in : in  std_logic;
        sync_out : out std_logic
    );
end entity sensor_sync;

architecture rtl of sensor_sync is
    signal pipe : std_logic_vector(STAGES - 1 downto 0) := (others => '0');
begin
    process (clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                pipe <= (others => '0');
            else
                pipe(0) <= async_in;
                for i in 1 to STAGES - 1 loop
                    pipe(i) <= pipe(i - 1);
                end loop;
            end if;
        end if;
    end process;

    sync_out <= pipe(STAGES - 1);
end architecture rtl;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Emits a one-cycle strobe on each 0-to-1 transition
entity edge_detector is
    port (
        clk          : in  std_logic;
        rst          : in  std_logic;
        signal_in    : in  std_logic;
        rising_pulse : out std_logic
    );
end entity edge_detector;

architecture rtl of edge_detector is
    signal signal_d : std_logic := '0';
begin
    process (clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                signal_d <= '0';
            else
                signal_d <= signal_in;
            end if;
        end if;
    end process;

    rising_pulse <= signal_in and not signal_d;
end architecture rtl;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Accumulates encoder ticks per window and outputs shaft speed in RPM
entity rpm_meter is
    generic (
        CLK_FREQ_HZ   : positive := 100_000_000;
        SLOTS_PER_REV : positive := 20;
        WINDOW_MS     : positive := 100
    );
    port (
        clk         : in  std_logic;
        rst         : in  std_logic;
        pulse_in    : in  std_logic;
        sample_tick : out std_logic;
        pulse_count : out unsigned(15 downto 0);
        rpm_out     : out unsigned(15 downto 0)
    );
end entity rpm_meter;

architecture rtl of rpm_meter is
    constant WINDOW_CYCLES : natural := (CLK_FREQ_HZ / 1000) * WINDOW_MS;
    constant RPM_SCALE     : natural := 60_000 / WINDOW_MS;

    signal window_counter  : natural range 0 to WINDOW_CYCLES - 1 := 0;
    signal pulse_counter   : natural range 0 to 1_000_000 := 0;
    signal pulse_reg       : unsigned(15 downto 0) := (others => '0');
    signal rpm_reg         : unsigned(15 downto 0) := (others => '0');
    signal sample_tick_reg : std_logic := '0';
begin
    process (clk)
        variable rpm_i : integer;
    begin
        if rising_edge(clk) then
            sample_tick_reg <= '0';

            if rst = '1' then
                window_counter  <= 0;
                pulse_counter   <= 0;
                pulse_reg       <= (others => '0');
                rpm_reg         <= (others => '0');
                sample_tick_reg <= '0';
            else
                if pulse_in = '1' then
                    if pulse_counter < 1_000_000 then
                        pulse_counter <= pulse_counter + 1;
                    end if;
                end if;

                if window_counter = WINDOW_CYCLES - 1 then
                    window_counter  <= 0;
                    sample_tick_reg <= '1';

                    if pulse_counter > 65_535 then
                        pulse_reg <= to_unsigned(65_535, pulse_reg'length);
                    else
                        pulse_reg <= to_unsigned(pulse_counter, pulse_reg'length);
                    end if;

                    rpm_i := (pulse_counter * RPM_SCALE) / SLOTS_PER_REV;
                    if rpm_i > 65_535 then
                        rpm_reg <= to_unsigned(65_535, rpm_reg'length);
                    elsif rpm_i < 0 then
                        rpm_reg <= (others => '0');
                    else
                        rpm_reg <= to_unsigned(rpm_i, rpm_reg'length);
                    end if;

                    pulse_counter <= 0;
                else
                    window_counter <= window_counter + 1;
                end if;
            end if;
        end if;
    end process;

    sample_tick <= sample_tick_reg;
    pulse_count <= pulse_reg;
    rpm_out     <= rpm_reg;
end architecture rtl;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Computes duty command from setpoint error with bounded integrator state
entity pid_controller is
    generic (
        KP           : integer := 48;
        KI           : integer := 2;
        KD           : integer := 0;
        INTEGRAL_MIN : integer := -20_000;
        INTEGRAL_MAX : integer := 20_000;
        DUTY_MAX     : natural := 65_535
    );
    port (
        clk          : in  std_logic;
        rst          : in  std_logic;
        enable       : in  std_logic;
        sample_tick  : in  std_logic;
        setpoint_rpm : in  unsigned(15 downto 0);
        measured_rpm : in  unsigned(15 downto 0);
        duty_out     : out unsigned(15 downto 0);
        error_out    : out signed(15 downto 0)
    );
end entity pid_controller;

architecture rtl of pid_controller is
    signal duty_reg     : integer range 0 to DUTY_MAX := 0;
    signal error_reg    : integer range -32_768 to 32_767 := 0;
    signal prev_error   : integer range -32_768 to 32_767 := 0;
    signal integral_reg : integer range INTEGRAL_MIN to INTEGRAL_MAX := 0;
begin
    process (clk)
        variable set_i         : integer;
        variable meas_i        : integer;
        variable err_v         : integer;
        variable deriv_v       : integer;
        variable integral_next : integer;
        variable control_v     : integer;
    begin
        if rising_edge(clk) then
            if rst = '1' then
                duty_reg     <= 0;
                error_reg    <= 0;
                prev_error   <= 0;
                integral_reg <= 0;
            elsif enable = '0' then
                duty_reg     <= 0;
                error_reg    <= 0;
                prev_error   <= 0;
                integral_reg <= 0;
            elsif sample_tick = '1' then
                set_i  := to_integer(setpoint_rpm);
                meas_i := to_integer(measured_rpm);
                err_v  := set_i - meas_i;

                if err_v > 32_767 then
                    err_v := 32_767;
                elsif err_v < -32_768 then
                    err_v := -32_768;
                end if;

                integral_next := integral_reg + err_v;
                if integral_next > INTEGRAL_MAX then
                    integral_next := INTEGRAL_MAX;
                elsif integral_next < INTEGRAL_MIN then
                    integral_next := INTEGRAL_MIN;
                end if;

                deriv_v   := err_v - prev_error;
                control_v := (KP * err_v) + (KI * integral_next) + (KD * deriv_v);

                if control_v < 0 then
                    duty_reg <= 0;
                elsif control_v > DUTY_MAX then
                    duty_reg <= DUTY_MAX;
                else
                    duty_reg <= control_v;
                end if;

                error_reg    <= err_v;
                prev_error   <= err_v;
                integral_reg <= integral_next;
            end if;
        end if;
    end process;

    duty_out  <= to_unsigned(duty_reg, duty_out'length);
    error_out <= to_signed(error_reg, error_out'length);
end architecture rtl;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Generates a fixed-frequency pulse-width modulated drive signal
entity pwm_generator is
    generic (
        CLK_FREQ_HZ : positive := 100_000_000;
        PWM_FREQ_HZ : positive := 20_000
    );
    port (
        clk     : in  std_logic;
        rst     : in  std_logic;
        enable  : in  std_logic;
        duty_in : in  unsigned(15 downto 0);
        pwm_out : out std_logic
    );
end entity pwm_generator;

architecture rtl of pwm_generator is
    constant PWM_PERIOD_CYCLES : natural := CLK_FREQ_HZ / PWM_FREQ_HZ;

    signal counter   : natural range 0 to PWM_PERIOD_CYCLES - 1 := 0;
    signal threshold : natural range 0 to PWM_PERIOD_CYCLES := 0;
begin
    process (clk)
        variable scaled_threshold : integer;
    begin
        if rising_edge(clk) then
            if rst = '1' then
                counter   <= 0;
                threshold <= 0;
            else
                scaled_threshold := (to_integer(duty_in) * PWM_PERIOD_CYCLES) / 65_535;
                if scaled_threshold < 0 then
                    threshold <= 0;
                elsif scaled_threshold > PWM_PERIOD_CYCLES then
                    threshold <= PWM_PERIOD_CYCLES;
                else
                    threshold <= scaled_threshold;
                end if;

                if counter = PWM_PERIOD_CYCLES - 1 then
                    counter <= 0;
                else
                    counter <= counter + 1;
                end if;
            end if;
        end if;
    end process;

    pwm_out <= '1' when (enable = '1' and counter < threshold) else '0';
end architecture rtl;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Drives eight multiplexed seven-segment digits for target and measured speed
entity sevenseg_mux is
    generic (
        CLK_FREQ_HZ : positive := 100_000_000;
        REFRESH_HZ  : positive := 1_000
    );
    port (
        clk         : in  std_logic;
        rst         : in  std_logic;
        upper_value : in  unsigned(15 downto 0);
        lower_value : in  unsigned(15 downto 0);
        ca          : out std_logic;
        cb          : out std_logic;
        cc          : out std_logic;
        cd          : out std_logic;
        ce          : out std_logic;
        cf          : out std_logic;
        cg          : out std_logic;
        dp          : out std_logic;
        an          : out std_logic_vector(7 downto 0)
    );
end entity sevenseg_mux;

architecture rtl of sevenseg_mux is
    constant DIGIT_TICK_CYCLES : natural := CLK_FREQ_HZ / (REFRESH_HZ * 8);

    signal refresh_counter : natural range 0 to DIGIT_TICK_CYCLES - 1 := 0;
    signal digit_index     : natural range 0 to 7 := 0;
    signal an_reg          : std_logic_vector(7 downto 0) := (others => '1');
    signal seg_reg         : std_logic_vector(6 downto 0) := (others => '1');

    function to_bcd4(value : integer) return std_logic_vector is
        variable temp   : integer;
        variable digit0 : integer;
        variable digit1 : integer;
        variable digit2 : integer;
        variable digit3 : integer;
        variable bcd    : std_logic_vector(15 downto 0);
    begin
        temp := value;
        if temp < 0 then
            temp := 0;
        elsif temp > 9999 then
            temp := temp mod 10000;
        end if;

        digit3 := temp / 1000;
        temp   := temp mod 1000;
        digit2 := temp / 100;
        temp   := temp mod 100;
        digit1 := temp / 10;
        digit0 := temp mod 10;

        bcd(15 downto 12) := std_logic_vector(to_unsigned(digit3, 4));
        bcd(11 downto 8)  := std_logic_vector(to_unsigned(digit2, 4));
        bcd(7 downto 4)   := std_logic_vector(to_unsigned(digit1, 4));
        bcd(3 downto 0)   := std_logic_vector(to_unsigned(digit0, 4));
        return bcd;
    end function;

    function digit_to_segments(digit : std_logic_vector(3 downto 0)) return std_logic_vector is
        variable segments : std_logic_vector(6 downto 0);
    begin
        case digit is
            when "0000" => segments := "0000001";
            when "0001" => segments := "1001111";
            when "0010" => segments := "0010010";
            when "0011" => segments := "0000110";
            when "0100" => segments := "1001100";
            when "0101" => segments := "0100100";
            when "0110" => segments := "0100000";
            when "0111" => segments := "0001111";
            when "1000" => segments := "0000000";
            when "1001" => segments := "0000100";
            when others => segments := "1111111";
        end case;
        return segments;
    end function;
begin
    process (clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                refresh_counter <= 0;
                digit_index     <= 0;
            else
                if refresh_counter = DIGIT_TICK_CYCLES - 1 then
                    refresh_counter <= 0;
                    if digit_index = 7 then
                        digit_index <= 0;
                    else
                        digit_index <= digit_index + 1;
                    end if;
                else
                    refresh_counter <= refresh_counter + 1;
                end if;
            end if;
        end if;
    end process;

    process (digit_index, upper_value, lower_value)
        variable upper_bcd     : std_logic_vector(15 downto 0);
        variable lower_bcd     : std_logic_vector(15 downto 0);
        variable current_digit : std_logic_vector(3 downto 0);
        variable next_an       : std_logic_vector(7 downto 0);
    begin
        upper_bcd := to_bcd4(to_integer(upper_value));
        lower_bcd := to_bcd4(to_integer(lower_value));

        case digit_index is
            when 0 => current_digit := lower_bcd(3 downto 0);
            when 1 => current_digit := lower_bcd(7 downto 4);
            when 2 => current_digit := lower_bcd(11 downto 8);
            when 3 => current_digit := lower_bcd(15 downto 12);
            when 4 => current_digit := upper_bcd(3 downto 0);
            when 5 => current_digit := upper_bcd(7 downto 4);
            when 6 => current_digit := upper_bcd(11 downto 8);
            when others => current_digit := upper_bcd(15 downto 12);
        end case;

        next_an := (others => '1');
        next_an(digit_index) := '0';

        an_reg  <= next_an;
        seg_reg <= digit_to_segments(current_digit);
    end process;

    an <= an_reg;
    ca <= seg_reg(6);
    cb <= seg_reg(5);
    cc <= seg_reg(4);
    cd <= seg_reg(3);
    ce <= seg_reg(2);
    cf <= seg_reg(1);
    cg <= seg_reg(0);
    dp <= '1';
end architecture rtl;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Serializes individual bytes into standard 8-N-1 UART frames
entity uart_tx is
    generic (
        CLK_FREQ_HZ : positive := 100_000_000;
        BAUD_RATE   : positive := 115_200
    );
    port (
        clk      : in  std_logic;
        rst      : in  std_logic;
        tx_data  : in  std_logic_vector(7 downto 0);
        tx_valid : in  std_logic;
        tx_busy  : out std_logic;
        txd      : out std_logic
    );
end entity uart_tx;

architecture rtl of uart_tx is
    constant BAUD_DIV : natural := CLK_FREQ_HZ / BAUD_RATE;

    type state_t is (IDLE, START_BIT, DATA_BITS, STOP_BIT);

    signal state       : state_t := IDLE;
    signal baud_count  : natural range 0 to BAUD_DIV - 1 := 0;
    signal bit_index   : natural range 0 to 7 := 0;
    signal shift_reg   : std_logic_vector(7 downto 0) := (others => '0');
    signal txd_reg     : std_logic := '1';
    signal tx_busy_reg : std_logic := '0';
begin
    process (clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                state       <= IDLE;
                baud_count  <= 0;
                bit_index   <= 0;
                shift_reg   <= (others => '0');
                txd_reg     <= '1';
                tx_busy_reg <= '0';
            else
                case state is
                    when IDLE =>
                        txd_reg     <= '1';
                        tx_busy_reg <= '0';
                        baud_count  <= 0;
                        bit_index   <= 0;

                        if tx_valid = '1' then
                            shift_reg   <= tx_data;
                            tx_busy_reg <= '1';
                            state       <= START_BIT;
                        end if;

                    when START_BIT =>
                        txd_reg <= '0';
                        if baud_count = BAUD_DIV - 1 then
                            baud_count <= 0;
                            state      <= DATA_BITS;
                        else
                            baud_count <= baud_count + 1;
                        end if;

                    when DATA_BITS =>
                        txd_reg <= shift_reg(bit_index);
                        if baud_count = BAUD_DIV - 1 then
                            baud_count <= 0;
                            if bit_index = 7 then
                                bit_index <= 0;
                                state     <= STOP_BIT;
                            else
                                bit_index <= bit_index + 1;
                            end if;
                        else
                            baud_count <= baud_count + 1;
                        end if;

                    when STOP_BIT =>
                        txd_reg <= '1';
                        if baud_count = BAUD_DIV - 1 then
                            baud_count  <= 0;
                            tx_busy_reg <= '0';
                            state       <= IDLE;
                        else
                            baud_count <= baud_count + 1;
                        end if;
                end case;
            end if;
        end if;
    end process;

    txd     <= txd_reg;
    tx_busy <= tx_busy_reg;
end architecture rtl;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Formats periodic setpoint and RPM readings as ASCII lines over UART
entity telemetry_uart is
    generic (
        CLK_FREQ_HZ : positive := 100_000_000;
        BAUD_RATE   : positive := 115_200
    );
    port (
        clk          : in  std_logic;
        rst          : in  std_logic;
        sample_tick  : in  std_logic;
        setpoint_rpm : in  unsigned(15 downto 0);
        measured_rpm : in  unsigned(15 downto 0);
        txd          : out std_logic
    );
end entity telemetry_uart;

architecture rtl of telemetry_uart is
    constant FRAME_LEN : natural := 13;

    signal tx_data        : std_logic_vector(7 downto 0) := (others => '0');
    signal tx_valid       : std_logic := '0';
    signal tx_busy        : std_logic;
    signal sending        : std_logic := '0';
    signal frame_index    : natural range 0 to FRAME_LEN - 1 := 0;
    signal setpoint_latch : unsigned(15 downto 0) := (others => '0');
    signal measured_latch : unsigned(15 downto 0) := (others => '0');

    function nibble_to_ascii(nibble : std_logic_vector(3 downto 0)) return std_logic_vector is
        variable ascii_v : std_logic_vector(7 downto 0);
    begin
        case nibble is
            when "0000" => ascii_v := x"30";
            when "0001" => ascii_v := x"31";
            when "0010" => ascii_v := x"32";
            when "0011" => ascii_v := x"33";
            when "0100" => ascii_v := x"34";
            when "0101" => ascii_v := x"35";
            when "0110" => ascii_v := x"36";
            when "0111" => ascii_v := x"37";
            when "1000" => ascii_v := x"38";
            when "1001" => ascii_v := x"39";
            when "1010" => ascii_v := x"41";
            when "1011" => ascii_v := x"42";
            when "1100" => ascii_v := x"43";
            when "1101" => ascii_v := x"44";
            when "1110" => ascii_v := x"45";
            when others => ascii_v := x"46";
        end case;
        return ascii_v;
    end function;

    function frame_byte(
        index_v : natural;
        set_v   : unsigned(15 downto 0);
        meas_v  : unsigned(15 downto 0)
    ) return std_logic_vector is
        variable byte_v : std_logic_vector(7 downto 0);
    begin
        case index_v is
            when 0  => byte_v := x"53";
            when 1  => byte_v := nibble_to_ascii(std_logic_vector(set_v(15 downto 12)));
            when 2  => byte_v := nibble_to_ascii(std_logic_vector(set_v(11 downto 8)));
            when 3  => byte_v := nibble_to_ascii(std_logic_vector(set_v(7 downto 4)));
            when 4  => byte_v := nibble_to_ascii(std_logic_vector(set_v(3 downto 0)));
            when 5  => byte_v := x"20";
            when 6  => byte_v := x"52";
            when 7  => byte_v := nibble_to_ascii(std_logic_vector(meas_v(15 downto 12)));
            when 8  => byte_v := nibble_to_ascii(std_logic_vector(meas_v(11 downto 8)));
            when 9  => byte_v := nibble_to_ascii(std_logic_vector(meas_v(7 downto 4)));
            when 10 => byte_v := nibble_to_ascii(std_logic_vector(meas_v(3 downto 0)));
            when 11 => byte_v := x"0D";
            when others => byte_v := x"0A";
        end case;
        return byte_v;
    end function;
begin
    uart_tx_i : entity work.uart_tx
        generic map (
            CLK_FREQ_HZ => CLK_FREQ_HZ,
            BAUD_RATE   => BAUD_RATE
        )
        port map (
            clk      => clk,
            rst      => rst,
            tx_data  => tx_data,
            tx_valid => tx_valid,
            tx_busy  => tx_busy,
            txd      => txd
        );

    process (clk)
    begin
        if rising_edge(clk) then
            tx_valid <= '0';

            if rst = '1' then
                sending        <= '0';
                frame_index    <= 0;
                setpoint_latch <= (others => '0');
                measured_latch <= (others => '0');
                tx_data        <= (others => '0');
            else
                if sending = '0' then
                    if sample_tick = '1' then
                        setpoint_latch <= setpoint_rpm;
                        measured_latch <= measured_rpm;
                        sending        <= '1';
                        frame_index    <= 0;
                    end if;
                elsif tx_busy = '0' then
                    tx_data  <= frame_byte(frame_index, setpoint_latch, measured_latch);
                    tx_valid <= '1';

                    if frame_index = FRAME_LEN - 1 then
                        sending     <= '0';
                        frame_index <= 0;
                    else
                        frame_index <= frame_index + 1;
                    end if;
                end if;
            end if;
        end if;
    end process;
end architecture rtl;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Integrates sensing, PID regulation, PWM output, display, and serial telemetry
entity motor_control_top is
    generic (
        CLK_FREQ_HZ          : positive := 100_000_000;
        SENSOR_SLOTS_PER_REV : positive := 20;
        SPEED_WINDOW_MS      : positive := 100;
        PWM_FREQ_HZ          : positive := 20_000
    );
    port (
        CLK100MHZ  : in  std_logic;
        CPU_RESETN : in  std_logic;
        BTNC       : in  std_logic;
        BTNU       : in  std_logic;
        BTND       : in  std_logic;
        SW         : in  std_logic_vector(15 downto 0);
        LED        : out std_logic_vector(15 downto 0);
        CA         : out std_logic;
        CB         : out std_logic;
        CC         : out std_logic;
        CD         : out std_logic;
        CE         : out std_logic;
        CF         : out std_logic;
        CG         : out std_logic;
        DP         : out std_logic;
        AN         : out std_logic_vector(7 downto 0);
        sensor_in  : in  std_logic;
        pwm_out    : out std_logic;
        dir_out    : out std_logic;
        uart_txd   : out std_logic
    );
end entity motor_control_top;

architecture rtl of motor_control_top is
    signal rst          : std_logic;
    signal sensor_syncd : std_logic;
    signal sensor_edge  : std_logic;
    signal sample_tick  : std_logic;
    signal pulse_count  : unsigned(15 downto 0);
    signal measured_rpm : unsigned(15 downto 0);
    signal setpoint_rpm : unsigned(15 downto 0);
    signal manual_duty  : unsigned(15 downto 0);
    signal pid_duty     : unsigned(15 downto 0);
    signal applied_duty : unsigned(15 downto 0);
    signal pid_error    : signed(15 downto 0);
    signal pwm_drive    : std_logic;
begin
    rst <= (not CPU_RESETN) or BTNC;

    setpoint_rpm <= resize(unsigned(SW(11 downto 0)), 16);
    manual_duty  <= unsigned(SW(11 downto 0) & "0000");
    applied_duty <= manual_duty when BTND = '1' else pid_duty;

    sensor_sync_i : entity work.sensor_sync
        port map (
            clk      => CLK100MHZ,
            rst      => rst,
            async_in => sensor_in,
            sync_out => sensor_syncd
        );

    edge_detector_i : entity work.edge_detector
        port map (
            clk          => CLK100MHZ,
            rst          => rst,
            signal_in    => sensor_syncd,
            rising_pulse => sensor_edge
        );

    rpm_meter_i : entity work.rpm_meter
        generic map (
            CLK_FREQ_HZ   => CLK_FREQ_HZ,
            SLOTS_PER_REV => SENSOR_SLOTS_PER_REV,
            WINDOW_MS     => SPEED_WINDOW_MS
        )
        port map (
            clk         => CLK100MHZ,
            rst         => rst,
            pulse_in    => sensor_edge,
            sample_tick => sample_tick,
            pulse_count => pulse_count,
            rpm_out     => measured_rpm
        );

    pid_controller_i : entity work.pid_controller
        port map (
            clk          => CLK100MHZ,
            rst          => rst,
            enable       => BTNU,
            sample_tick  => sample_tick,
            setpoint_rpm => setpoint_rpm,
            measured_rpm => measured_rpm,
            duty_out     => pid_duty,
            error_out    => pid_error
        );

    pwm_generator_i : entity work.pwm_generator
        generic map (
            CLK_FREQ_HZ => CLK_FREQ_HZ,
            PWM_FREQ_HZ => PWM_FREQ_HZ
        )
        port map (
            clk     => CLK100MHZ,
            rst     => rst,
            enable  => BTNU,
            duty_in => applied_duty,
            pwm_out => pwm_drive
        );

    sevenseg_mux_i : entity work.sevenseg_mux
        generic map (
            CLK_FREQ_HZ => CLK_FREQ_HZ
        )
        port map (
            clk         => CLK100MHZ,
            rst         => rst,
            upper_value => setpoint_rpm,
            lower_value => measured_rpm,
            ca          => CA,
            cb          => CB,
            cc          => CC,
            cd          => CD,
            ce          => CE,
            cf          => CF,
            cg          => CG,
            dp          => DP,
            an          => AN
        );

    telemetry_uart_i : entity work.telemetry_uart
        generic map (
            CLK_FREQ_HZ => CLK_FREQ_HZ,
            BAUD_RATE   => 115_200
        )
        port map (
            clk          => CLK100MHZ,
            rst          => rst,
            sample_tick  => sample_tick,
            setpoint_rpm => setpoint_rpm,
            measured_rpm => measured_rpm,
            txd          => uart_txd
        );