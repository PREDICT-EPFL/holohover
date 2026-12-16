#ifndef HOLOHOVER_DRIVERS_PMW3389DM_HPP
#define HOLOHOVER_DRIVERS_PMW3389DM_HPP

#include <gpiod.h>

class PMW3389DM
{
public:
    PMW3389DM();
    ~PMW3389DM();

    bool begin(const char* device, const char* n_reset_line_name);
    bool begin(const char* device, const char* n_reset_chipname, unsigned int n_reset_line_offset);
    void stop();

    int read_reg(uint8_t address, uint8_t* rx_buf);
    int write_reg(uint8_t address, uint8_t data);
    int power_up_and_upload_firmware();
    int init_burst_read();
    int burst_read(uint8_t* rx_buf);

private:
    bool begin_common(const char* device);

    gpiod_chip* chip;
#ifdef HOLOHOVER_GPIOD_V2
    // libgpiod 2.x: a line is owned through a request on its chip
    bool request_output(unsigned int offset, const char* consumer, int value);
    gpiod_line_request* line;
#else
    gpiod_line* line;
#endif
    int fd;
};

#endif //HOLOHOVER_DRIVERS_PMW3389DM_HPP
