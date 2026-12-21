#ifndef APP_CLI_REPLY_H
#define APP_CLI_REPLY_H

/* ==========================================================================
 * CMFOC_Prog1.0 UART Protocol Structured Status & Parameter Reply Formatters
 * ========================================================================== */

void app_cli_reply_pwmcfg(void);
void app_cli_reply_version(void);
void app_cli_reply_hpmode(const char *prefix);
void app_cli_reply_board(void);
void app_cli_reply_status(void);
void app_cli_reply_params(unsigned axis_idx);
void app_cli_reply_can_show(void);
void app_cli_reply_comp(unsigned axis_idx);
void app_cli_reply_encdiag(void);
void app_cli_reply_fbsources(void);
void app_cli_reply_fbparams(unsigned axis_idx);
void app_cli_reply_help(void);

#endif /* APP_CLI_REPLY_H */
