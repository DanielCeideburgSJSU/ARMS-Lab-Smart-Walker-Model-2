#!/bin/bash
# light handle preset (true pounds, both sides the same)
sed -i '/^left_push_to_move *=/d' ~/walker_settings.txt; echo 'left_push_to_move = 0.6' >> ~/walker_settings.txt
sed -i '/^right_push_to_move *=/d' ~/walker_settings.txt; echo 'right_push_to_move = 0.6' >> ~/walker_settings.txt
sed -i '/^left_sensitivity *=/d' ~/walker_settings.txt; echo 'left_sensitivity = 65' >> ~/walker_settings.txt
sed -i '/^right_sensitivity *=/d' ~/walker_settings.txt; echo 'right_sensitivity = 65' >> ~/walker_settings.txt
sed -i '/^left_pull_to_reverse *=/d' ~/walker_settings.txt; echo 'left_pull_to_reverse = 3.5' >> ~/walker_settings.txt
sed -i '/^right_pull_to_reverse *=/d' ~/walker_settings.txt; echo 'right_pull_to_reverse = 3.5' >> ~/walker_settings.txt
sed -i '/^speed_up_rate *=/d' ~/walker_settings.txt; echo 'speed_up_rate = 0.4' >> ~/walker_settings.txt
sed -i '/^creep_guard_seconds *=/d' ~/walker_settings.txt; echo 'creep_guard_seconds = 4' >> ~/walker_settings.txt
echo 'LIGHT preset set - applies at the next arms-off.'
