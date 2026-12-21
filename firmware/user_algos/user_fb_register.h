#ifndef USER_FB_REGISTER_H
#define USER_FB_REGISTER_H

/* Called once during firmware boot by foc_fb_registry_init() BEFORE flash_store_load().
 * Register all custom user-developed feedback sources here via foc_fb_register(). */
void user_fb_register_all(void);

#endif /* USER_FB_REGISTER_H */
