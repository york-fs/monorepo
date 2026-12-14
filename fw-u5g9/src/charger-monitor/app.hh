#pragma once

/* Called once from main() after board initialisation. */
void app_init(void);

/* Called repeatedly from the main loop. Must never block. */
void app_poll(void);
