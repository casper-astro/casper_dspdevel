library ieee, common_pkg_lib, vunit_lib;
use IEEE.std_logic_1164.all;
use common_pkg_lib.common_pkg.all;
context vunit_lib.vunit_context;

entity tb_tb_vu_pulse_ext is
  generic (
    g_extension : natural;
    runner_cfg : string
  );
end tb_tb_vu_pulse_ext;

architecture tb of tb_tb_vu_pulse_ext is

  signal rst : std_logic := '0';
  signal clk : std_logic;
  signal tb_end : std_logic;
  signal test_msg : string(1 to 80);
  signal test_pass : boolean;

begin
  tb_ut : entity work.tb_pulse_ext
    generic map(
      g_extension => g_extension
    )
    port map
    (
      o_clk => clk,
      o_tb_end => tb_end,
      o_test_msg => test_msg,
      o_test_pass => test_pass
    );

  p_vunit : process
  begin
    test_runner_setup(runner, runner_cfg);
    wait until tb_end = '1';
    test_runner_cleanup(runner);
    wait;
  end process;

  p_verify : process (clk)
  begin
    if rising_edge(clk) then
      check(test_pass, "Test Failed: " & test_msg);
    end if;
  end process;
end tb;