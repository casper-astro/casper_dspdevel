-- A VHDL implementation of the CASPER pulse_ext block.
-- @author: Mydon Solutions.

library IEEE, common_pkg_lib;
use IEEE.std_logic_1164.all;
use common_pkg_lib.common_pkg.all;

entity tb_pulse_ext is
  generic (
    g_extension : natural := 4;
    g_rising_not_falling_edge_detect : boolean := TRUE
  );
  port (
    o_rst : out std_logic;
    o_clk : out std_logic;
    o_tb_end : out std_logic;
    o_test_pass : out boolean;
    o_test_msg : out string(1 to 80)
  );
end entity;

architecture rtl of tb_pulse_ext is
  constant clk_period : time := 10 ns;

  signal tb_end : std_logic := '0';
  signal rst : std_logic;
  signal clk : std_logic := '1';

  signal s_pulse_in : std_logic;
  signal s_pulse_out : std_logic;
  signal s_pulse_exp : std_logic;
  signal start : std_logic;
begin

  clk <= (not clk) or tb_end after clk_period/2;
  rst <= '1', '0' after clk_period * 3;
  o_clk <= clk;
  o_rst <= rst;
  o_tb_end <= tb_end;

  p_stimuli : process
  begin
    start <= '0';
    -- setup and reset hold
    s_pulse_in <= '0';
    -- s_pulse_exp <= '1';
    -- s_pulse_exp <= 'U';
    -- wait for clk_period;
    -- s_pulse_exp <= '1';
    -- wait for clk_period * (g_extension);
    s_pulse_exp <= '0';
    wait until rst = '0';
    wait for clk_period * 20;
    for repeat in 0 to 1 loop
      start <= '1';
      s_pulse_in <= '1';
      wait for clk_period; --
      s_pulse_exp <= '1';

      -- o_pulse extended high for...
      if g_rising_not_falling_edge_detect then
        wait for 1 * clk_period;
      else
        wait for 3 * clk_period;
      end if;
      s_pulse_in <= '0';

      -- o_pulse goes low after...
      if g_rising_not_falling_edge_detect then
        -- g_extension+1 clks after rising_edge
        wait for (g_extension - 1) * clk_period;
      else
        wait for (g_extension - 1) * clk_period;
      end if;
      s_pulse_exp <= '0';

      -- stability for...
      wait for 10 * clk_period;
    end loop;
    tb_end <= '1';
    wait;
  end process;

  p_verify : process (clk)
    variable v_test_pass : boolean := TRUE;
    variable v_test_msg : string(1 to o_test_msg'length) := (others => '.');
  begin
    if (start = '1') then
      v_test_pass := s_pulse_out = s_pulse_exp;
    else
      v_test_pass := True;
    end if;
    if not v_test_pass then
      v_test_msg := pad("Pulse extension failed. Expected: " & std_logic'image(s_pulse_exp) & " but got: " & std_logic'image(s_pulse_out), o_test_msg'length, '.');
      report "Pulse extension failed. Expected: " & std_logic'image(s_pulse_exp) & " but got: " & std_logic'image(s_pulse_out) severity failure;
    end if;
    o_test_msg <= v_test_msg;
    o_test_pass <= v_test_pass;
  end process;

  u_dut : entity work.pulse_ext
    generic map(
      g_extension => g_extension,
      g_rising_not_falling_edge_detect => g_rising_not_falling_edge_detect
    )
    port map
    (
      clk => clk,
      ce => not rst,

      i_pulse => s_pulse_in,
      o_pulse => s_pulse_out
    );
end architecture;
