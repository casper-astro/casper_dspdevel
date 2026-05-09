-- A VHDL implementation of the CASPER addr_bram_vacc.
-- @author: Talon Myburgh
-- @company: Mydon Solutions

-------------------------------------------------------------
-- institution  : RAL, UCB
-- Engineer     : Wei Liu
-- History      : V1.1 - delayed the output and we for 1 clk,
--                       to match the casper block.
--                       Note: the first output cycle is weird,
--                             so we have to throw that away.
--                       TODO: re-design this block might be necessary.
-------------------------------------------------------------

library IEEE, common_pkg_lib,
casper_misc_lib, common_components_lib, casper_adder_lib,
casper_delay_lib, casper_counter_lib;
use IEEE.std_logic_1164.all;
use common_pkg_lib.common_pkg.all;

entity addr_bram_vacc is
  generic (
    g_vector_length : natural := 16;
    g_output_type : string := "SIGNED";
    g_bit_w : natural := 32
  );
  port (
    clk : in std_logic;
    ce : in std_logic;
    new_acc : in std_logic;
    din : in std_logic_vector;
    addr : out std_logic_vector(ceil_log2(g_vector_length) - 1 downto 0) := (others => '0');
    we : out std_logic := '0';
    dout : out std_logic_vector(g_bit_w - 1 downto 0) := (others => '0')
  );
end addr_bram_vacc;

architecture rtl of addr_bram_vacc is
  signal s_delay_new_acc : std_logic := '0';
  signal s_delay_din : std_logic_vector(din'range);
  signal s_pulse_ext_out : std_logic;
  signal s_a : std_logic_vector(g_bit_w - 1 downto 0);
  signal s_b : std_logic_vector(g_bit_w - 1 downto 0);
  signal s_delay_bram_in : std_logic_vector(g_bit_w - 1 downto 0);
  signal s_delay_bram_out : std_logic_vector(g_bit_w - 1 downto 0);
  signal s_mux_out : std_logic_vector(g_bit_w - 1 downto 0);
  signal we_d0 : std_logic := '0';
  signal dout_d0 : std_logic_vector(g_bit_w - 1 downto 0);
  signal addr_d0 : std_logic_vector(ceil_log2(g_vector_length) - 1 downto 0) := (others => '0');

begin

  --------------------------------------------------------------
  -- delay new_acc signal
  --------------------------------------------------------------
  delay_new_acc : process (clk)
  begin
    if rising_edge(clk) and ce = '1' then
      s_delay_new_acc <= new_acc;
    end if;
  end process;

  --------------------------------------------------------------
  -- delay din signal
  --------------------------------------------------------------
  delay_din : entity common_components_lib.common_delay
    generic map(
      g_dat_w => din'LENGTH,
      g_depth => 2
    )
    port map
    (
      clk => clk,
      in_val => '1',
      in_dat => din,
      out_dat => s_delay_din
    );

  --------------------------------------------------------------
  -- pulse extend
  --------------------------------------------------------------
  pulse_ext : entity casper_misc_lib.pulse_ext
    generic map(
      g_extension => g_vector_length
    )
    port map
    (
      clk => clk,
      ce => ce,
      i_pulse => new_acc,
      o_pulse => s_pulse_ext_out
    );

  --------------------------------------------------------------
  -- mux block
  --------------------------------------------------------------
  s_mux_out <= s_delay_bram_out when s_pulse_ext_out = '0' else
    (others => '0') when s_pulse_ext_out = '1' else
    (others => 'X');

  --------------------------------------------------------------
  -- delay mux output
  --------------------------------------------------------------
  delay_mux_out : entity common_components_lib.common_delay
    generic map(
      g_dat_w => g_bit_w,
      g_depth => 2
    )
    port map
    (
      clk => clk,
      in_val => '1',
      in_dat => s_mux_out,
      out_dat => s_b
    );

  --------------------------------------------------------------
  -- resize din signal
  --------------------------------------------------------------

  s_a <= RESIZE_SVEC(s_delay_din, g_bit_w) when g_output_type = "SIGNED" else
    RESIZE_UVEC(s_delay_din, g_bit_w);

  --------------------------------------------------------------
  -- adder block
  --------------------------------------------------------------
  add_a_b : entity casper_adder_lib.common_add_sub
    generic map(
      g_direction => "ADD",
      g_representation => g_output_type,
      g_pipeline_input => 0,
      g_pipeline_output => 2,
      g_in_dat_w => g_bit_w,
      g_out_dat_w => g_bit_w
    )
    port map
    (
      clk => clk,
      clken => ce,
      in_a => s_a,
      in_b => s_b,
      result => s_delay_bram_in
    );

  --------------------------------------------------------------
  -- delay bram
  --------------------------------------------------------------
  delay_bram_blk : entity casper_delay_lib.delay_bram
    generic map(
      g_delay => g_vector_length - 4,
      g_ram_primitive => "block",
      g_ram_latency => 2
    )
    port map
    (
      clk => clk,
      ce => ce,
      din => s_delay_bram_in,
      dout => s_delay_bram_out
    );

  --------------------------------------------------------------
  -- delay s_delay_bram_out signal
  --------------------------------------------------------------
  delay_bram_out : process (clk)
  begin
    if rising_edge(clk) and ce = '1' then
      dout_d0 <= s_delay_bram_out;
      dout <= dout_d0;
    end if;
  end process;

  --------------------------------------------------------------
  -- delay s_pulse_ext_out signal
  --------------------------------------------------------------
  delay_s_pulse_ext_out : process (clk)
  begin
    if rising_edge(clk) and ce = '1' then
      we_d0 <= s_pulse_ext_out;
      we <= we_d0;
    end if;
  end process;

  --------------------------------------------------------------
  -- counter - need a synchronous reset, hence use common_counter
  --------------------------------------------------------------
  addr_counter : entity casper_counter_lib.common_counter
    generic map(
      g_width => ceil_log2(g_vector_length)
    )
    port map
    (
      clk => clk, --! Clock signal
      clken => ce,
      cnt_clr => s_delay_new_acc,
      count => addr_d0
    );

  addr_out : process (clk) begin
    if rising_edge(clk) then
      addr <= addr_d0;
    end if;
  end process;
end rtl;
