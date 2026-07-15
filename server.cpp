#include <memory>
#include <algorithm>
#include <string>
#include <print>
#include <vector>
#include <thread>
#include <lwip/tcp.h>
#include <pico/async_context.h>
#include <pico/cyw43_arch.h>
#include <pico/multicore.h>
#include <cyw43.h>

#include "hx8357d.h"
#include "server.h"

extern HX8357D tft;

extern void beep(uint pin, uint freq_hz, uint duration_ms);

inline constexpr auto HttpMethod = "POST";
const char retflow[] = "HTTP/1.1 200 OK\r\n"
                       "Date: Sat, 14 Feb 2026 20:52:00 GMT\r\n"
                       "Server: Apache/2.4.41 (Ubuntu)\r\n"
                       "Content-Type: text/plain; charset=utf-8\r\n"
                       "Content-Length: 15\r\n"
                       "Connection: close\r\n\r\n"

                       "Received: learn";

inline constexpr auto Port = 80;
inline constexpr auto Backlog = 5;
inline constexpr auto PollTime = 10;
inline constexpr auto PollLimit = PollTime * 3;

struct tcp_server_t
{
    tcp_pcb *server_pcb;
    bool complete;
    ip_addr_t gw;
    async_context_t *context;
};

struct tcp_connect_state_t
{
    std::vector<uint8_t> recvBuf;
    int contentLength = -1;
    bool headersParsed = false;
    int bodyStart = 0;
    tcp_pcb *pcb;
    int sent_len;
    int header_len;
    int result_len;
    int poll_elapsed = 0;
    ip_addr_t *gw;
};

void Beep()
{
    beep(15, 262, 100);
}

err_t tcp_close_client_connection(tcp_connect_state_t *con_state, tcp_pcb *client_pcb, err_t close_err)
{
    if (client_pcb)
    {
        tcp_arg(client_pcb, nullptr);
        tcp_sent(client_pcb, nullptr);
        tcp_recv(client_pcb, nullptr);
        tcp_poll(client_pcb, nullptr, 0);
        tcp_err(client_pcb, nullptr);

        err_t err = tcp_close(client_pcb);

        if (err != ERR_OK)
        {
            printf("close failed %d, calling abort\n", err);
            tcp_abort(client_pcb);
            close_err = ERR_ABRT;
        }

        if (con_state)
        {
            delete con_state;
        }
    }

    return close_err;
}

err_t tcp_server_sent(tcp_connect_state_t *con_state, tcp_pcb *pcb, u16_t len)
{
    printf("tcp_server_sent %u\n", len);
    con_state->sent_len += len;

    if (con_state->sent_len >= con_state->header_len + con_state->result_len)
    {
        printf("all done");
        return tcp_close_client_connection(con_state, pcb, ERR_OK);
    }

    return ERR_OK;
}

void processPacket(const uint8_t *data, uint16_t len)
{
    uint16_t pos = 0;

    // Read sprites
    uint8_t numSprites = data[pos++];
    uint8_t lineH = data[pos++];

    struct Sprite
    {
        uint16_t w, h;
        const uint16_t *pixels;
    };
    std::vector<Sprite> sprites(numSprites);

    for (uint8_t i = 0; i < numSprites; i++)
    {
        uint8_t id = data[pos++];
        uint16_t w = (data[pos] << 8) | data[pos + 1];
        pos += 2;
        uint16_t h = (data[pos] << 8) | data[pos + 1];
        pos += 2;
        uint32_t dlen = (data[pos] << 24) | (data[pos + 1] << 16) | (data[pos + 2] << 8) | data[pos + 3];
        pos += 5;
        sprites[id] = {w, h, reinterpret_cast<const uint16_t *>(&data[pos])};
        printf("len: %d\n", dlen);
        pos += dlen;
    }

    // Read chunks
    tft.fillScreenDMA(Color::rgb(247, 138, 71));
    tft.setCursor(0, 0);
    uint8_t numChunks = data[pos++];
    while (pos < len && numChunks-- > 0)
    {
        uint8_t type = data[pos++];
        if (type == 0) // sprite
        {
            uint8_t id = data[pos++];
            auto &sp = sprites[id];

            if (tft.cursorX() + sp.w > tft.width())
                tft.setCursor(0, tft.cursorY() + lineH);

            uint16_t yOffset = (lineH - sp.h) / 2;
            tft.waitDMA();
            tft.setAddrWindow(tft.cursorX(), tft.cursorY() + yOffset,
                              tft.cursorX() + sp.w - 1,
                              tft.cursorY() + yOffset + sp.h - 1);
            tft.writePixels(sp.pixels, sp.w * sp.h);
            //   tft.writeDMA(sp.pixels.data(), sp.w * sp.h);
            //   tft.waitDMA();
            tft.setCursor(tft.cursorX() + sp.w, tft.cursorY());
        }
        else if (type == 1) // newline
        {
            tft.setCursor(0, tft.cursorY() + lineH);
        }
    }

    tft.waitDMA();
}

err_t tcp_server_recv(tcp_connect_state_t *con_state, tcp_pcb *pcb, pbuf *p, err_t err)
{
    if (!p)
    {
        printf("connection closed\n");
        return tcp_close_client_connection(con_state, pcb, ERR_OK);
    }

    printf("received: %d\n", p->tot_len);

    if (p->tot_len > 0)
    {
        // Append to persistent buffer
        size_t oldSize = con_state->recvBuf.size();
        con_state->recvBuf.resize(oldSize + p->tot_len);
        pbuf_copy_partial(p, con_state->recvBuf.data() + oldSize, p->tot_len, 0);
        // printf("recv: tot_len=%d, recvBuf=%d, headersParsed=%d, contentLength=%d, bodyReceived=%d\n",
        //        p->tot_len,
        //        (int)con_state->recvBuf.size(),
        //        con_state->headersParsed,
        //        con_state->contentLength,
        //        con_state->headersParsed ? (int)con_state->recvBuf.size() - con_state->bodyStart : -1);
        // Parse headers if not done yet
        if (!con_state->headersParsed)
        {
            // Find \r\n\r\n
            auto &buf = con_state->recvBuf;
            for (size_t i = 0; i + 3 < buf.size(); i++)
            {
                if (buf[i] == '\r' && buf[i + 1] == '\n' && buf[i + 2] == '\r' && buf[i + 3] == '\n')
                {
                    con_state->bodyStart = i + 4;
                    con_state->headersParsed = true;

                    // Parse Content-Length
                    std::string headers(buf.begin(), buf.begin() + i);
                    auto pos = headers.find("Content-Length: ");
                    if (pos != std::string::npos)
                        con_state->contentLength = std::stoi(headers.substr(pos + 16));
                    break;
                }
            }
        }

        // Check if we have the full body
        if (con_state->headersParsed && con_state->contentLength >= 0)
        {
            int bodyReceived = con_state->recvBuf.size() - con_state->bodyStart;
            if (bodyReceived >= con_state->contentLength)
            {
                // We have the complete body — process it
                tcp_write(pcb, retflow, sizeof(retflow), 0);
                tcp_output(pcb);

                uint8_t *body = con_state->recvBuf.data() + con_state->bodyStart;
                // tft.fillScreen(Color::rgb(247, 138, 71));
                // tft.setSmoothLineSpacing(0);
                // tft.setCursor(0, 0);
                processPacket(body, con_state->contentLength);
                multicore_fifo_push_blocking(1);
            }
        }

        tcp_recved(pcb, p->tot_len);
    }

    pbuf_free(p);
    return ERR_OK;
}

// err_t tcp_server_recv(tcp_connect_state_t *con_state, tcp_pcb *pcb, pbuf *p, err_t err)
// {
//     std::vector<char> buffer;
//     buffer.resize(513);

//     if (!p)
//     {
//         printf("connection closed\n");
//         return tcp_close_client_connection(con_state, pcb, ERR_OK);
//     }

//     if (p->tot_len > 0)
//     {
//         printf("tcp_server_recv %d err %d\n", p->tot_len, err);

//         pbuf_copy_partial(p,
//                           buffer.data(),
//                           p->tot_len > buffer.size() - 1 ? buffer.size() - 1 : p->tot_len,
//                           0);

//         buffer.data()[p->tot_len] = '\0';
//         printf("%s\n", buffer.data());

//         if (strncmp(HttpMethod, buffer.data(), sizeof(HttpMethod) - 1) == 0)
//         {
//             tcp_write(pcb, retflow, sizeof(retflow), 0);
//             tcp_output(pcb);

//             int i = 0;

//             while (i < p->tot_len)
//             {
//                 if (strncmp("Content-Length: ", &buffer.data()[i], 16) == 0)
//                 {
//                     // printf("%s\n", &buffer.data()[i]);
//                     // printf("found it at %d\n", i);
//                 }
//                 else if (strncmp("\r\n\r\n", &buffer.data()[i], 4) == 0)
//                 {
//                     // printf("found the ending here %d\n", i);
//                     //  lcd_ctrl->Clear();
//                     //  lcd_ctrl->Home();
//                     //  lcd_ctrl->Print(&buffer.data()[i + 4]);
//                     tft.fillScreen(Color::rgb(255, 150, 180));
//                     tft.setCursor(0, 0);
//                     // tft.print(&buffer.data()[i + 4]);
//                     tft.setSmoothLineSpacing(0);
//                     constexpr uint8_t sizes[] = {32, 24, 20, 16};
//                     uint8_t size = tft.bestFitSize(tft.width(), tft.height(), &buffer.data()[i + 4], sizes, 4);
//                     tft.printSmooth(0, 0, &buffer.data()[i + 4], Color::BLACK, Color::rgb(255, 150, 180), size);
//                     multicore_reset_core1();
//                     multicore_launch_core1(Beep);
//                 }

//                 i++;
//             }
//         }
//         else
//         {
//             tcp_close_client_connection(con_state, pcb, ERR_RTE);
//         }

//         tcp_recved(pcb, p->tot_len);
//     }

//     pbuf_free(p);
//     return ERR_OK;
// }

err_t tcp_server_poll(tcp_connect_state_t *con_state, tcp_pcb *pcb)
{
    printf("tcp_server_poll_fn\n");

    if ((con_state->poll_elapsed += PollTime) < PollLimit)
    {
        return ERR_OK;
    }

    return tcp_close_client_connection(con_state, pcb, ERR_OK);
}

void tcp_server_err(tcp_connect_state_t *con_state, err_t err)
{
    if (err != ERR_ABRT)
    {
        printf("tcp_client_err_fn %d\n", err);
        tcp_close_client_connection(con_state, con_state->pcb, err);
    }
}

err_t tcp_server_accept(tcp_server_t *state, tcp_pcb *client_pcb, err_t err)
{
    if (err != ERR_OK || !client_pcb)
    {
        printf("failure in accept\n");
        return ERR_VAL;
    }

    printf("client connected\n");

    tcp_connect_state_t *con_state = new (std::nothrow) tcp_connect_state_t;
    if (con_state == nullptr)
    {
        printf("failed to allocate connect state\n");
        return ERR_MEM;
    }

    con_state->pcb = client_pcb;
    con_state->gw = &state->gw;

    tcp_arg(client_pcb, con_state);
    tcp_sent(client_pcb, reinterpret_cast<tcp_sent_fn>(tcp_server_sent));
    tcp_recv(client_pcb, reinterpret_cast<tcp_recv_fn>(tcp_server_recv));
    tcp_poll(client_pcb, reinterpret_cast<tcp_poll_fn>(tcp_server_poll), PollTime);
    tcp_err(client_pcb, reinterpret_cast<tcp_err_fn>(tcp_server_err));

    return ERR_OK;
}

bool tcp_server_open(tcp_server_t *state)
{
    tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);

    if (!pcb)
    {
        printf("failed to create pcb");
        return false;
    }

    err_t err = tcp_bind(pcb, IP_ANY_TYPE, Port);
    if (err)
    {
        printf("failed to bind to port %d\n", Port);
        return false;
    }

    state->server_pcb = tcp_listen_with_backlog(pcb, Backlog);
    if (!state->server_pcb)
    {
        printf("failed to listen\n");

        if (pcb)
        {
            tcp_close(pcb);
        }

        return false;
    }

    tcp_arg(state->server_pcb, state);
    tcp_accept(state->server_pcb, reinterpret_cast<tcp_accept_fn>(tcp_server_accept));

    return true;
}

void StartServer()
{
    auto *state = new tcp_server_t;

    state->context = cyw43_arch_async_context(); // not needed maybe

    printf("Opening server...\n");
    if (!tcp_server_open(state))
    {
        printf("Failed to open server...\n");
    }
}