radius = 13.13 * 1e-3

rpm = 3000
t = 1

rad_pm = rpm * 2 * 3.14159
rad_ps = rad_pm / 60

v = radius * rad_ps

a = v / t

print(v)
print(a)

# motor main loop delay
rpm = 4000
rev_ps = 4000 / 60
deg_ps = rev_ps * 360
t_twelve_deg_s = (12 / deg_ps)
t_twelve_deg_us = t_twelve_deg_s * 1000 * 1000

hall_dt_us = t_twelve_deg_us
main_loop_freq_hz = (1000 * 1000) / hall_dt_us
main_loop_freq_khz = main_loop_freq_hz / 1000

print(hall_dt_us) # shows 500us
print(main_loop_freq_hz)
print(main_loop_freq_khz)