// The wire of Katapult (update section 3, #212): a command split into frames and a reply put back
// together. The bytes are those of the host side that updated the toolhead on the bench (#24).
#include <cstring>
#include <unity.h>

#include "../../targets/host/platform/AssertFailed.hpp"
#include "vertex/proto/Katapult.hpp"

using namespace vertex;
namespace kat = vertex::proto::katapult;

void setUp() {}
void tearDown() {}

namespace
{

hal::CanFrame replyFrame(const uint8_t* bytes, uint8_t length)
{
    hal::CanFrame f;
    f.id = kat::ID_REPLY;
    f.dlc = length;
    std::memcpy(f.data.data(), bytes, length);
    return f;
}

void test_a_command_with_no_payload_is_one_frame()
{
    const kat::Packet p = kat::makeCommand(kat::CMD_CONNECT, nullptr, 0);
    const uint8_t expected[8] = {0x01, 0x88, 0x11, 0x00, 0xF1, 0x7C, 0x99, 0x03};
    TEST_ASSERT_EQUAL(1, p.frames());
    TEST_ASSERT_EQUAL_HEX32(0x200, p.frame(0).id);
    TEST_ASSERT_EQUAL(8, p.frame(0).dlc);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, p.frame(0).data.data(), 8);
}

void test_a_payload_is_counted_in_words_and_split_into_frames_of_eight()
{
    const uint8_t address[4] = {0x00, 0x28, 0x00, 0x08};
    const kat::Packet p = kat::makeCommand(kat::CMD_REQUEST_BLOCK, address, 4);
    const uint8_t first[8] = {0x01, 0x88, 0x14, 0x01, 0x00, 0x28, 0x00, 0x08};
    const uint8_t last[4] = {0x99, 0x18, 0x99, 0x03};
    TEST_ASSERT_EQUAL(2, p.frames());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(first, p.frame(0).data.data(), 8);
    TEST_ASSERT_EQUAL(4, p.frame(1).dlc);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(last, p.frame(1).data.data(), 4);
}

void test_a_block_of_64_bytes_is_ten_frames()
{
    uint8_t payload[68] = {};
    TEST_ASSERT_EQUAL(10, kat::makeCommand(kat::CMD_SEND_BLOCK, payload, 68).frames());
}

const uint8_t ACK_OF_EOF[12] = {0x01, 0x88, 0xA0, 0x01, 0x13, 0x00,
                                0x00, 0x00, 0x9A, 0x65, 0x99, 0x03};

void test_a_reply_is_put_back_together()
{
    kat::ReplyReader reader;
    TEST_ASSERT_EQUAL(kat::Reply::Incomplete, reader.push(replyFrame(ACK_OF_EOF, 8)));
    TEST_ASSERT_EQUAL(kat::Reply::Done, reader.push(replyFrame(ACK_OF_EOF + 8, 4)));
    TEST_ASSERT_EQUAL_HEX8(kat::REPLY_ACK, reader.command());
    TEST_ASSERT_EQUAL(4, reader.length());
    TEST_ASSERT_EQUAL_HEX32(kat::CMD_EOF, kat::le32(reader.payload()));
}

void test_a_reply_with_a_wrong_crc_or_header_or_trailer_is_bad()
{
    for (const int at : {0, 4, 8, 11}) {
        uint8_t bytes[12];
        std::memcpy(bytes, ACK_OF_EOF, sizeof bytes);
        bytes[at] = static_cast<uint8_t>(bytes[at] ^ 0xFFU);
        kat::ReplyReader reader;
        kat::Reply result = reader.push(replyFrame(bytes, 8));
        if (result == kat::Reply::Incomplete) {
            result = reader.push(replyFrame(bytes + 8, 4));
        }
        TEST_ASSERT_EQUAL(kat::Reply::Bad, result);
    }
}

void test_a_reply_longer_than_any_command_answers_is_bad()
{
    const uint8_t head[8] = {0x01, 0x88, 0xA0, 0xFF, 0, 0, 0, 0};
    kat::ReplyReader reader;
    TEST_ASSERT_EQUAL(kat::Reply::Bad, reader.push(replyFrame(head, 8)));
}

void test_a_reader_starts_over_after_a_reset()
{
    kat::ReplyReader reader;
    (void)reader.push(replyFrame(ACK_OF_EOF, 8));
    reader.reset();
    (void)reader.push(replyFrame(ACK_OF_EOF, 8));
    TEST_ASSERT_EQUAL(kat::Reply::Done, reader.push(replyFrame(ACK_OF_EOF + 8, 4)));
}

} // namespace

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_command_with_no_payload_is_one_frame);
    RUN_TEST(test_a_payload_is_counted_in_words_and_split_into_frames_of_eight);
    RUN_TEST(test_a_block_of_64_bytes_is_ten_frames);
    RUN_TEST(test_a_reply_is_put_back_together);
    RUN_TEST(test_a_reply_with_a_wrong_crc_or_header_or_trailer_is_bad);
    RUN_TEST(test_a_reply_longer_than_any_command_answers_is_bad);
    RUN_TEST(test_a_reader_starts_over_after_a_reset);
    return UNITY_END();
}
