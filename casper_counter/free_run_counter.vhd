-- A VHDL free-running up-counter module with asynch reset.
-- @author: Talon Myburgh
-- @company: Mydon Solutions
library IEEE;
use IEEE.std_logic_1164.all;
use IEEE.numeric_std.all;

entity free_run_counter is
  generic (
    g_cnt_w : natural := 4;
    g_cnt_up_not_down : boolean := TRUE;
    g_cnt_initial_value : natural := 0;
    g_cnt_signed : boolean := TRUE
  );
  port (
    clk : in std_logic;
    ce : in std_logic;
    reset : in std_logic;
    enable : in std_logic := '1';
    count : out std_logic_vector(g_cnt_w - 1 downto 0)
  );
end entity;

architecture rtl of free_run_counter is
  constant c_max_count : natural := 2 ** g_cnt_w - 1;

  signal s_count : std_logic_vector(g_cnt_w - 1 downto 0);

begin

  process (clk, reset)
    variable cnt : integer range 0 to c_max_count := g_cnt_initial_value;
  begin
    if (reset = '1') then
      cnt := g_cnt_initial_value;
    elsif (rising_edge(clk) and ce = '1') then
      if enable = '1' then
        if g_cnt_up_not_down then
          cnt := cnt + 1;
        else
          if (cnt = 0) then
            cnt := c_max_count;
          else
            cnt := cnt - 1;
          end if;
        end if;
      end if;
    end if;
    if g_cnt_signed then
      s_count <= std_logic_vector(TO_SIGNED(cnt, g_cnt_w));
    else
      s_count <= std_logic_vector(TO_UNSIGNED(cnt, g_cnt_w));
    end if;
  end process;

  count <= s_count;

end architecture;