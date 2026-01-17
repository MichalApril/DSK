/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dfsdm.h"
#include "dma.h"
#include "lcd.h"
#include "quadspi.h"
#include "sai.h"
#include "spi.h"
#include "usart.h"
#include "usb_host.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdlib.h>
#include "stm32l476g_discovery_glass_lcd.h"
#include "arm_math.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FFT_LEN 512
#define SAMPLE_RATE 44100

#define TEMPLATE_LEN 12
#define RECORDING_LEN 22
#define MATCH_THRESHOLD 25000
#define NUM_WORDS 4
#define VARIANTS 5
#define TOTAL_TEMPLATES (NUM_WORDS * VARIANTS)
#define TEMPLATE_LEN 12
#define RECORDING_LEN 22
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

int32_t RecBuff[2048];
volatile uint32_t DmaRecHalfBuffCplt = 0;
volatile uint32_t DmaRecBuffCplt = 0;
float recorded_word[RECORDING_LEN][8];
arm_rfft_fast_instance_f32 fft_handler;
float fft_in[FFT_LEN];
float fft_out[FFT_LEN];
float fft_mag[FFT_LEN / 2];
char msg[100];
char raw_buf[150];
float current_bands[8];
const uint8_t TEMPLATE_MAP[TOTAL_TEMPLATES] = {
    0, 0, 0, 0, 0,
    1, 1, 1, 1, 1,
    2, 2, 2, 2, 2,
    3, 3, 3, 3, 3
};

char* WORD_NAMES[] = {"UP", "DOWN", "LEFT", "RIGHT"};

const uint32_t ALL_TEMPLATES[TOTAL_TEMPLATES][TEMPLATE_LEN][8] = {

		{
//UP
		  { 26012, 93944, 236094, 1001598, 1000289, 282792, 233890, 127909 },

		  { 23642, 131428, 350844, 1556535, 1257813, 458459, 208108, 144193 },

		  { 41331, 37879, 19691, 49114, 47764, 12355, 7324, 7444 },

		  { 10723, 3037, 3674, 11785, 11554, 7092, 6387, 6102 },

		  { 18785, 12112, 12358, 12662, 22727, 25471, 22329, 15036 },

		  { 17201, 9502, 10542, 18722, 21254, 21435, 16280, 12809 },

		  { 25952, 3290, 4571, 3711, 5897, 8562, 8067, 7653 },

		  { 21091, 4621, 3370, 3042, 5082, 6541, 6961, 7355 },

		  { 7492, 4278, 2635, 3042, 5111, 6996, 6889, 7188 },

		  { 13665, 4465, 5489, 6324, 6339, 8336, 6369, 6596 },

		  { 12182, 2875, 2819, 2452, 4031, 6633, 6596, 6335 },

		  { 12813, 2880, 3017, 2621, 3629, 6492, 5964, 5126 },

		},{

		  { 79943, 158620, 209903, 1135486, 613209, 211358, 94088, 77737 },

		  { 86850, 101635, 218861, 596001, 261220, 67872, 30110, 30638 },

		  { 6855, 5129, 4841, 13246, 9093, 6447, 5592, 5343 },

		  { 15330, 3759, 6855, 7001, 7125, 12358, 16748, 12861 },

		  { 27190, 11382, 7458, 19051, 29887, 27415, 28475, 16725 },

		  { 11686, 2136, 3645, 4041, 4276, 7078, 7031, 11146 },

		  { 16960, 3660, 5027, 3840, 4930, 7034, 6449, 6169 },

		  { 20990, 3966, 4534, 3990, 4480, 6899, 6294, 5692 },

		  { 15105, 2844, 1830, 2018, 4060, 6307, 6616, 5620 },

		  { 15425, 4910, 3303, 3237, 4822, 6403, 6098, 5744 },

		  { 17653, 3754, 3025, 2355, 4005, 6240, 5978, 5851 },

		  { 17597, 6259, 4590, 3731, 4353, 7694, 6186, 5516 },

		},

		{

		  { 64954, 109164, 126986, 607509, 471772, 262739, 97105, 84892 },

		  { 88582, 166004, 228648, 1390803, 885716, 327064, 170827, 104522 },

		  { 43469, 14824, 18123, 52571, 35461, 24859, 14962, 12652 },

		  { 12579, 7190, 3239, 9892, 10817, 6918, 6303, 6394 },

		  { 25495, 9232, 18131, 20179, 50859, 57240, 53164, 28891 },

		  { 25404, 10009, 3025, 4172, 5224, 8933, 8766, 7221 },

		  { 15417, 6214, 3458, 5272, 6174, 10168, 8622, 15085 },

		  { 13709, 7081, 3854, 4686, 5500, 6818, 6526, 7227 },

		  { 17180, 8349, 6554, 6272, 7832, 9228, 8062, 7624 },

		  { 10761, 5789, 3265, 2128, 4053, 7058, 6762, 6264 },

		  { 25835, 3339, 3248, 2965, 3932, 6543, 6354, 5830 },

		  { 23678, 3335, 2208, 2238, 4294, 5924, 5870, 6048 },

		},{

		  { 127722, 193987, 546074, 2497262, 2630578, 605008, 316181, 175025 },

		  { 93177, 220756, 354519, 1273217, 630113, 245841, 175141, 107771 },

		  { 29141, 25027, 19924, 36643, 35999, 23188, 15458, 12131 },

		  { 26720, 5429, 13911, 27723, 51686, 79001, 62809, 43773 },

		  { 28174, 11603, 6000, 11409, 19175, 41135, 21914, 17367 },

		  { 17125, 2496, 5350, 4190, 8002, 13399, 14599, 9538 },

		  { 18620, 4556, 2915, 3457, 4861, 8447, 9532, 7328 },

		  { 11752, 1346, 2610, 3297, 4191, 7209, 7968, 5651 },

		  { 16861, 6455, 6384, 4727, 5453, 8145, 7224, 5908 },

		  { 16554, 4354, 4211, 3606, 4448, 6840, 6736, 5529 },

		  { 9645, 3664, 3136, 3920, 4419, 6825, 6326, 5214 },

		  { 16710, 7280, 6106, 5630, 6320, 8319, 7700, 6340 },

		},{

		  { 56846, 111899, 169544, 906524, 616672, 242608, 115539, 87466 },

		  { 37884, 27495, 15148, 28932, 28456, 14969, 10908, 9012 },

		  { 13594, 3515, 3878, 6606, 5841, 6896, 6110, 6168 },

		  { 9224, 6448, 9578, 17856, 23669, 32229, 23838, 16800 },

		  { 44794, 22330, 20868, 22149, 26433, 29252, 19239, 14858 },

		  { 15348, 6890, 6053, 6537, 6396, 8630, 7317, 5430 },

		  { 34016, 16211, 14455, 13673, 13714, 14531, 11311, 9225 },

		  { 23764, 6606, 7052, 6631, 6722, 8547, 6916, 6499 },

		  { 12388, 5718, 3951, 4760, 5501, 7699, 6623, 6917 },

		  { 9196, 3621, 3619, 3148, 4323, 6485, 6828, 6024 },

		  { 20425, 9782, 8364, 9763, 9262, 10643, 7536, 6662 },

		  { 12402, 5057, 2848, 3958, 4489, 6660, 5729, 5891 },

		},
//DOWN
		{

		  { 76540, 147281, 369205, 460947, 249070, 229697, 90835, 68811 },

		  { 108614, 78489, 215216, 751808, 302841, 208922, 92997, 57321 },

		  { 109689, 76239, 176207, 446035, 347728, 163836, 72554, 30676 },

		  { 117081, 87859, 179282, 437763, 435557, 147139, 93602, 49928 },

		  { 93174, 65249, 163896, 398990, 342113, 184507, 76040, 43233 },

		  { 89297, 75054, 168889, 466308, 328094, 184668, 113915, 91668 },

		  { 99847, 109120, 127346, 255051, 97773, 33521, 14206, 9713 },

		  { 92826, 99286, 62478, 16306, 32283, 20810, 9825, 7680 },

		  { 23078, 9908, 4388, 5287, 7156, 11877, 9033, 9493 },

		  { 16545, 4706, 3680, 4263, 5532, 8491, 9060, 8707 },

		  { 10556, 6416, 3567, 3401, 5185, 7243, 7188, 7953 },

		  { 7458, 3047, 2968, 3301, 3359, 6969, 5769, 5925 },

		},{

		  { 60642, 84298, 122506, 603587, 466684, 163763, 87462, 32195 },

		  { 34039, 143424, 168385, 713598, 642927, 203480, 133398, 61314 },

		  { 50573, 109175, 178357, 767911, 542406, 143569, 100608, 56795 },

		  { 47995, 98500, 131917, 489248, 245710, 98801, 64230, 51411 },

		  { 80332, 62483, 112218, 188763, 73132, 27536, 23723, 14065 },

		  { 89230, 80002, 49139, 21400, 34970, 19552, 15401, 7166 },

		  { 29303, 17818, 11517, 11916, 12810, 13083, 9444, 9572 },

		  { 12542, 5334, 2528, 3560, 4806, 7066, 7563, 6771 },

		  { 12435, 1528, 2521, 2663, 3827, 7019, 6792, 6279 },

		  { 17048, 2494, 2143, 2814, 3829, 6419, 6810, 6199 },

		  { 14330, 2462, 1937, 2808, 4009, 6804, 6577, 5737 },

		  { 11456, 4883, 4230, 3977, 4834, 6967, 6395, 6283 },

		},{

		  { 103542, 106161, 172132, 675152, 421905, 158340, 112845, 43336 },

		  { 61106, 138926, 161995, 652669, 519305, 169058, 111693, 34704 },

		  { 52482, 131570, 159731, 723770, 553737, 195536, 154418, 71344 },

		  { 65439, 104173, 202489, 575636, 397957, 153480, 108417, 66578 },

		  { 67150, 109404, 156549, 408779, 177257, 50220, 23078, 14066 },

		  { 86727, 47821, 129517, 150041, 58534, 24805, 15307, 7577 },

		  { 106661, 71843, 68073, 25164, 38815, 28501, 14486, 7817 },

		  { 69860, 21961, 11388, 9243, 10869, 15226, 13394, 10136 },

		  { 22936, 5136, 5716, 5379, 8707, 16975, 11878, 11491 },

		  { 8754, 5162, 4448, 4708, 8224, 13703, 11823, 13683 },

		  { 10058, 5496, 3828, 3805, 8063, 13871, 13531, 9593 },

		  { 17921, 4333, 2224, 3818, 5266, 10140, 11258, 8712 },

		},{

		  { 33193, 219451, 305794, 858822, 413525, 259302, 143654, 78946 },

		  { 35971, 99428, 225193, 638070, 447635, 183276, 86163, 37745 },

		  { 17128, 140634, 217083, 633926, 463316, 122514, 91697, 42757 },

		  { 53290, 108685, 136587, 547309, 259727, 108501, 68207, 52379 },

		  { 70889, 51822, 142998, 177954, 94696, 57737, 43402, 31785 },

		  { 97974, 25390, 32928, 21218, 16180, 14379, 19631, 6551 },

		  { 30518, 8877, 4214, 6139, 5495, 8487, 9090, 7698 },

		  { 11209, 2803, 1857, 3344, 4389, 8216, 9908, 8931 },

		  { 19824, 3868, 6069, 5276, 5144, 8122, 6577, 6424 },

		  { 7411, 4448, 1663, 2993, 4431, 6757, 5788, 5609 },

		  { 8826, 3465, 3150, 3684, 3979, 6512, 6075, 5443 },

		  { 7198, 3694, 2637, 2304, 3876, 6572, 5334, 5886 },

		},{

		  { 88561, 105984, 201564, 664058, 268977, 202182, 111910, 96327 },

		  { 78796, 102237, 287088, 740659, 537343, 238148, 92318, 74549 },

		  { 87844, 52451, 172402, 644089, 431836, 135473, 64835, 40832 },

		  { 81428, 62483, 167386, 642513, 254660, 74928, 39423, 26480 },

		  { 88402, 60723, 158200, 372591, 123373, 66959, 37261, 36233 },

		  { 93093, 50199, 94431, 38530, 36998, 25525, 18506, 8333 },

		  { 101130, 45304, 59613, 20901, 34104, 22713, 18939, 6987 },

		  { 24413, 13051, 10368, 8042, 8065, 10913, 11412, 10179 },

		  { 12588, 3677, 2610, 2994, 4199, 6279, 6836, 6785 },

		  { 15366, 2008, 2037, 2477, 3559, 5637, 6123, 5688 },

		  { 10880, 3233, 2005, 2181, 3357, 5741, 5598, 5379 },

		  { 11394, 2470, 1941, 3271, 3813, 6533, 6206, 5857 },

		},

//LEFT
	{

	  { 26810, 115483, 420040, 698466, 145352, 110119, 50543, 33144 },

	  { 60230, 141299, 314761, 1023032, 340825, 306314, 182982, 121108 },

	  { 90444, 113431, 163966, 405279, 167450, 115134, 50519, 25342 },

	  { 11317, 18929, 13796, 30388, 49415, 74243, 54908, 31261 },

	  { 35614, 10351, 8407, 10296, 10558, 10389, 8758, 7762 },

	  { 57001, 20524, 23932, 22148, 35523, 55591, 60861, 36908 },

	  { 30459, 12353, 7911, 9191, 12660, 24014, 22360, 11699 },

	  { 30927, 3894, 2147, 2904, 4479, 7388, 7497, 10548 },

	  { 25372, 9814, 8184, 6912, 7481, 8492, 7770, 6672 },

	  { 20918, 11271, 9371, 9662, 8061, 11375, 8933, 7716 },

	  { 26351, 1899, 3706, 2328, 4144, 6755, 5940, 5853 },

	  { 42034, 4268, 2767, 2751, 3525, 6475, 5969, 5102 },

	},{

	  { 33324, 125146, 246642, 699692, 245581, 171180, 96954, 66053 },

	  { 39032, 120925, 200694, 715540, 222830, 177990, 76290, 60737 },

	  { 63759, 44677, 88694, 167610, 94022, 47841, 32199, 16827 },

	  { 11976, 5873, 13982, 23928, 44186, 69655, 59271, 33405 },

	  { 20530, 4241, 4031, 4887, 3930, 6650, 5815, 6869 },

	  { 9344, 5651, 7719, 19511, 41235, 71109, 84448, 51296 },

	  { 8379, 5952, 3828, 2779, 3375, 6673, 6616, 6014 },

	  { 9264, 1545, 2873, 3177, 4381, 6910, 6470, 5354 },

	  { 12548, 1941, 2480, 3035, 3449, 6884, 5914, 5777 },

	  { 12743, 2671, 3222, 2435, 4565, 7078, 5802, 5630 },

	  { 18351, 4863, 5344, 4723, 5358, 6764, 7022, 6144 },

	  { 8444, 1875, 2275, 2637, 3454, 6276, 6179, 6368 },

	},{

	  { 11097, 99721, 277826, 782819, 241079, 211214, 108247, 76018 },

	  { 59314, 132154, 171748, 360771, 142573, 154165, 43937, 45487 },

	  { 40157, 14861, 12583, 42703, 65997, 76019, 101120, 61352 },

	  { 6598, 11740, 13592, 19471, 37661, 33704, 35969, 27552 },

	  { 11582, 4659, 4815, 13124, 12664, 21332, 18108, 10418 },

	  { 10251, 3246, 3818, 3170, 5004, 7312, 7917, 6838 },

	  { 23677, 3365, 3608, 2089, 4608, 6567, 5930, 5838 },

	  { 17612, 3423, 1849, 3120, 4592, 6220, 6260, 5337 },

	  { 6367, 6397, 4572, 4239, 5411, 7031, 5701, 6161 },

	  { 10811, 6613, 6601, 5641, 5319, 7470, 6593, 6142 },

	  { 14411, 4512, 3402, 3698, 4272, 6475, 6179, 5447 },

	  { 12212, 2949, 3332, 3743, 2940, 6685, 5811, 5730 },

	},{

	  { 35836, 117311, 398879, 1001717, 340679, 193072, 58430, 54214 },

	  { 69229, 139238, 157399, 395673, 159451, 110147, 49025, 36111 },

	  { 15915, 13124, 14919, 32640, 58404, 89211, 60899, 44069 },

	  { 15997, 3985, 2914, 4702, 4509, 7198, 6527, 6250 },

	  { 6108, 2912, 8248, 25925, 28485, 37015, 27608, 23691 },

	  { 19354, 5885, 8484, 9941, 30575, 36155, 46204, 31645 },

	  { 30361, 5647, 3897, 5189, 5148, 7801, 6979, 6199 },

	  { 5939, 2954, 1850, 2545, 4017, 5862, 6497, 5642 },

	  { 15414, 2420, 1814, 1959, 3585, 5998, 6102, 6431 },

	  { 9550, 3237, 3284, 3844, 4123, 6748, 6303, 6704 },

	  { 19756, 3625, 2411, 2649, 3681, 6951, 6162, 6200 },

	  { 21465, 7836, 5201, 5806, 7192, 8831, 7547, 5739 },

	},{

	  { 35050, 139609, 543495, 784088, 202500, 167429, 88095, 65959 },

	  { 34782, 158000, 533075, 1015910, 310836, 223964, 87740, 49162 },

	  { 66140, 56404, 44372, 61772, 45834, 65355, 57326, 36498 },

	  { 27719, 24391, 17567, 33612, 44326, 100862, 76595, 49201 },

	  { 13251, 4057, 5254, 4337, 5853, 11452, 9300, 8546 },

	  { 10922, 10155, 21235, 25799, 41721, 80399, 75673, 51208 },

	  { 20349, 7498, 8436, 8032, 7452, 11141, 8987, 7306 },

	  { 15838, 2551, 2984, 2370, 3273, 6656, 6072, 5366 },

	  { 18989, 2471, 2302, 2687, 4437, 6771, 6790, 6159 },

	  { 22423, 4960, 4249, 3747, 5021, 7513, 5321, 6883 },

	  { 19653, 4947, 6162, 4480, 4986, 7548, 6218, 6354 },

	  { 10025, 2439, 2215, 2370, 3847, 6446, 6337, 5520 },

	},
//RIGHT
    {
      { 108792, 163004, 295304, 603427, 443834, 148387, 27326, 24369 },
      { 122054, 129729, 209045, 805199, 625151, 201202, 63787, 40591 },
      { 115474, 116321, 199555, 620517, 514345, 156783, 43685, 22852 },
      { 60868, 97338, 118026, 494741, 360431, 195012, 59456, 31268 },
      { 25519, 9911, 20784, 15391, 15940, 34289, 15179, 10297 },
      { 17426, 6193, 10502, 18750, 15924, 38598, 14548, 7433 },
      { 23543, 13555, 24700, 32610, 82961, 125990, 217825, 145957 },
      { 13482, 11565, 11842, 13232, 23555, 45685, 53221, 33867 },
      { 26389, 12379, 8720, 8735, 9528, 16708, 11755, 10491 },
      { 17328, 9474, 7069, 9216, 7896, 11720, 9649, 9308 },
      { 29851, 6273, 4554, 4539, 5011, 8930, 8179, 7278 },
      { 22265, 4614, 2349, 2100, 3773, 8226, 6584, 6582 },
    },
    {
      { 91297, 198325, 503148, 518991, 542619, 158370, 86463, 72331 },
      { 29522, 369573, 786257, 579651, 756548, 126232, 59634, 52449 },
      { 99371, 221438, 385939, 1764820, 1700707, 546819, 164660, 96839 },
      { 63870, 74979, 102100, 34639, 53177, 71454, 39625, 20257 },
      { 22124, 10111, 14099, 41041, 57762, 83786, 69317, 53537 },
      { 16931, 10813, 7999, 34237, 54237, 113406, 129372, 71522 },
      { 55874, 35266, 18556, 7006, 12614, 21484, 20103, 12277 },
      { 47298, 20408, 17929, 17992, 19445, 23425, 19586, 16331 },
      { 41182, 14831, 13628, 14406, 12488, 16664, 13493, 11313 },
      { 14568, 3055, 2084, 3242, 3825, 6748, 6426, 6353 },
      { 21786, 4227, 3509, 3506, 5043, 7574, 7165, 6091 },
      { 30887, 11665, 9644, 10590, 10687, 11231, 8906, 7413 },
    },
    {
      { 92381, 215454, 556008, 373236, 535289, 112550, 51850, 43706 },
      { 78683, 191595, 390539, 829561, 588336, 128200, 35498, 31674 },
      { 79690, 185200, 263164, 1170612, 915463, 358280, 155817, 131622 },
      { 80460, 116716, 263386, 1001195, 731819, 281787, 61625, 35391 },
      { 75300, 59489, 108600, 67086, 51385, 55219, 26397, 20410 },
      { 22888, 14618, 30751, 79931, 116577, 168448, 85162, 82572 },
      { 18945, 9862, 10622, 42002, 70914, 157230, 194508, 161743 },
      { 17593, 6723, 6095, 7568, 12592, 18735, 15417, 11216 },
      { 12992, 4623, 5175, 5241, 11001, 19809, 14320, 13117 },
      { 34465, 7926, 7854, 9173, 9543, 17951, 13147, 9606 },
      { 45845, 11551, 12015, 12969, 12052, 15485, 11481, 9303 },
      { 34678, 5176, 3510, 3825, 4798, 6826, 6971, 6396 },
    },
    {
      { 70405, 99937, 202265, 933434, 359073, 173982, 23662, 18835 },
      { 75693, 53543, 122221, 649974, 419435, 194701, 27800, 15660 },
      { 64216, 53041, 153827, 143341, 74677, 107557, 28035, 18757 },
      { 15223, 6917, 7602, 7228, 9502, 7971, 7663, 6609 },
      { 15365, 5850, 9085, 24556, 30537, 49996, 59451, 72500 },
      { 11655, 4276, 5393, 9200, 22744, 41444, 58128, 48638 },
      { 17976, 3813, 2610, 2095, 3755, 6913, 6449, 5252 },
      { 18984, 8906, 7997, 8694, 8491, 9407, 6795, 7099 },
      { 26050, 8349, 4012, 4023, 5609, 7559, 5867, 6544 },
      { 8305, 1995, 3566, 2325, 4121, 6663, 5499, 6305 },
      { 11169, 1464, 2942, 3242, 3745, 6776, 6182, 5978 },
      { 26581, 3019, 3252, 3156, 3751, 6473, 5914, 5374 },
    },
    {
      { 95988, 73328, 127925, 753560, 300525, 126342, 36945, 16733 },
      { 79031, 48153, 149252, 321935, 224072, 131385, 51450, 13301 },
      { 11172, 10592, 12761, 7672, 12513, 8086, 6550, 5390 },
      { 29380, 9976, 13918, 29108, 37718, 56211, 50901, 52993 },
      { 24443, 8169, 6586, 20875, 45124, 68206, 112795, 93378 },
      { 18551, 14193, 10172, 11072, 10117, 13256, 14289, 10468 },
      { 17799, 4006, 4524, 5646, 8169, 13860, 12628, 8221 },
      { 21097, 7547, 4953, 5790, 11194, 16934, 14160, 8968 },
      { 20649, 16059, 8865, 5613, 6673, 11555, 9395, 6968 },
      { 6517, 5865, 3490, 4336, 6748, 9020, 8110, 5445 },
      { 25509, 6059, 5109, 3787, 6754, 9932, 9040, 7484 },
      { 29739, 3826, 4112, 3788, 4716, 7641, 6925, 5838 },
    }
};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
void Calculate_8_Bands(float* fft_mag, float* bands_out);
long Calculate_Match_Score(const uint32_t template[TEMPLATE_LEN][8]);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_LCD_Init();
  MX_QUADSPI_Init();
  MX_SAI1_Init();
  MX_SPI2_Init();
  MX_USART2_UART_Init();
  MX_USB_HOST_Init();
  MX_DFSDM1_Init();
  /* USER CODE BEGIN 2 */
  	BSP_LCD_GLASS_Init();
    BSP_LCD_GLASS_Clear();
    BSP_LCD_GLASS_DisplayString((uint8_t*)"READY");
    arm_rfft_fast_init_f32(&fft_handler, FFT_LEN);

    if(HAL_OK != HAL_DFSDM_FilterRegularStart_DMA(&hdfsdm1_filter0, RecBuff, 2048))
    {
      Error_Handler();
    }
    /* USER CODE END 2 */
      /* USER CODE BEGIN WHILE */
      while (1)
      {
        /* USER CODE BEGIN 3 */
          if (DmaRecHalfBuffCplt == 1 || DmaRecBuffCplt == 1)
          {
              int32_t* src_ptr = (DmaRecHalfBuffCplt == 1) ? &RecBuff[0] : &RecBuff[1024];
              if(DmaRecHalfBuffCplt) DmaRecHalfBuffCplt = 0;
              else DmaRecBuffCplt = 0;

              for (int i = 0; i < FFT_LEN; i++) fft_in[i] = (float)(src_ptr[i] >> 8);
              arm_rfft_fast_f32(&fft_handler, fft_in, fft_out, 0);
              arm_cmplx_mag_f32(fft_out, fft_mag, FFT_LEN / 2);
              fft_mag[0] = 0;

              Calculate_8_Bands(fft_mag, current_bands);

              float total_energy = 0;
              for(int k=0; k<8; k++) total_energy += current_bands[k];

              if (total_energy > 1500000.0f)
              {
                   BSP_LCD_GLASS_Clear();
                   BSP_LCD_GLASS_DisplayString((uint8_t*)"LISTN");

                   for(int k=0; k<8; k++) recorded_word[0][k] = current_bands[k];

                   for(int frame=1; frame < RECORDING_LEN; frame++)
                   {
                       while(DmaRecHalfBuffCplt == 0 && DmaRecBuffCplt == 0) {}
                       int32_t* rec_ptr = (DmaRecHalfBuffCplt == 1) ? &RecBuff[0] : &RecBuff[1024];
                       if(DmaRecHalfBuffCplt) DmaRecHalfBuffCplt = 0;
                       else DmaRecBuffCplt = 0;

                       for (int i = 0; i < FFT_LEN; i++) fft_in[i] = (float)(rec_ptr[i] >> 8);
                       arm_rfft_fast_f32(&fft_handler, fft_in, fft_out, 0);
                       arm_cmplx_mag_f32(fft_out, fft_mag, FFT_LEN / 2);
                       fft_mag[0] = 0;

                       Calculate_8_Bands(fft_mag, recorded_word[frame]);
                   }

                   long best_score = 9999999;
                   int best_template_idx = -1;

                   sprintf(msg, "\n--- ANALYSIS ---\n");
                   HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);

                   for(int t=0; t<TOTAL_TEMPLATES; t++)
                   {
                       long score = Calculate_Match_Score(ALL_TEMPLATES[t]);
                       int word_id = TEMPLATE_MAP[t];
                       if (score < 50000) {
                            sprintf(msg, "Tpl %d (%s): %ld\n", t, WORD_NAMES[word_id], score);
                            HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 50);
                       }

                       if (score < best_score) {
                           best_score = score;
                           best_template_idx = t;
                       }
                   }

                   sprintf(msg, "\r\n===== DATA LOGGER ======\r\n{\r\n");
                   HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);

                   for(int r=0; r<TEMPLATE_LEN; r++)
                   {
                       sprintf(raw_buf, "  { %4d, %4d, %4d, %4d, %4d, %4d, %4d, %4d },\r\n",
                               (int)recorded_word[r][0], (int)recorded_word[r][1],
                               (int)recorded_word[r][2], (int)recorded_word[r][3],
                               (int)recorded_word[r][4], (int)recorded_word[r][5],
                               (int)recorded_word[r][6], (int)recorded_word[r][7]);
                       HAL_UART_Transmit(&huart2, (uint8_t*)raw_buf, strlen(raw_buf), 100);
                   }
                   sprintf(msg, "}\r\n==================================\r\n");
                   HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);

                   BSP_LCD_GLASS_Clear();

                   if (best_score < MATCH_THRESHOLD && best_template_idx != -1)
                   {
                       int word_id = TEMPLATE_MAP[best_template_idx];
                       BSP_LCD_GLASS_DisplayString((uint8_t*)WORD_NAMES[word_id]);

                       sprintf(msg, ">>> WINNER: %s <<<\n", WORD_NAMES[word_id]);
                       HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);

                       for(int i=0; i<3; i++) { HAL_GPIO_TogglePin(LD_G_GPIO_Port, LD_G_Pin); HAL_Delay(80); }
                   }
                   else
                   {
                       BSP_LCD_GLASS_DisplayString((uint8_t*)"UNKNOWN");
                       sprintf(msg, "UNKNOWN (Best: %ld)\n", best_score);
                       HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);
                   }

                   HAL_Delay(1000);
                   BSP_LCD_GLASS_Clear();
                   BSP_LCD_GLASS_DisplayString((uint8_t*)"READY");
                   DmaRecHalfBuffCplt = 0; DmaRecBuffCplt = 0;
              }
          }

        /* USER CODE END 3 */
  }

}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_LSE
                              |RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_SAI1|RCC_PERIPHCLK_USB;
  PeriphClkInit.Sai1ClockSelection = RCC_SAI1CLKSOURCE_PLLSAI1;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLLSAI1;
  PeriphClkInit.PLLSAI1.PLLSAI1Source = RCC_PLLSOURCE_MSI;
  PeriphClkInit.PLLSAI1.PLLSAI1M = 1;
  PeriphClkInit.PLLSAI1.PLLSAI1N = 48;
  PeriphClkInit.PLLSAI1.PLLSAI1P = RCC_PLLP_DIV17;
  PeriphClkInit.PLLSAI1.PLLSAI1Q = RCC_PLLQ_DIV4;
  PeriphClkInit.PLLSAI1.PLLSAI1R = RCC_PLLR_DIV2;
  PeriphClkInit.PLLSAI1.PLLSAI1ClockOut = RCC_PLLSAI1_SAI1CLK|RCC_PLLSAI1_48M2CLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
long Calculate_Match_Score(const uint32_t template[TEMPLATE_LEN][8])
{
    float total_template_energy = 0;

    for(int i=0; i<TEMPLATE_LEN; i++) {
        for(int k=0; k<8; k++) {
            total_template_energy += (float)template[i][k];
        }
    }
    if(total_template_energy < 10.0f) return 9999999;

    long best_offset_score = 9999999;
    int max_offset = RECORDING_LEN - TEMPLATE_LEN;

    for(int offset = 0; offset <= max_offset; offset++)
    {
        float total_fragment_energy = 0;
        for(int i=0; i<TEMPLATE_LEN; i++) {
            for(int k=0; k<8; k++) {
                total_fragment_energy += recorded_word[i + offset][k];
            }
        }

        if(total_fragment_energy < 100.0f)
        {
            continue;
        }

        float current_error = 0;
        for(int i=0; i<TEMPLATE_LEN; i++) {
            for(int k=0; k<8; k++) {
                float tpl_pct = ((float)template[i][k] / total_template_energy) * 10000.0f;
                float rec_pct = (recorded_word[i + offset][k] / total_fragment_energy) * 10000.0f;

                float diff = rec_pct - tpl_pct;
                if(diff < 0) diff = -diff;
                current_error += diff;
            }
        }

        if((long)current_error < best_offset_score) {
            best_offset_score = (long)current_error;
        }
    }

    return best_offset_score;
}

void Calculate_8_Bands(float* fft_mag, float* bands_out)
{
    for(int i=0; i<8; i++) bands_out[i] = 0;
    for(int i=1; i<4; i++)   bands_out[0] += fft_mag[i];
    for(int i=4; i<8; i++)   bands_out[1] += fft_mag[i];
    for(int i=8; i<16; i++)  bands_out[2] += fft_mag[i];
    for(int i=16; i<32; i++) bands_out[3] += fft_mag[i];
    for(int i=32; i<64; i++) bands_out[4] += fft_mag[i];
    for(int i=64; i<128;i++) bands_out[5] += fft_mag[i];
    for(int i=128;i<192;i++) bands_out[6] += fft_mag[i];
    for(int i=192;i<255;i++) bands_out[7] += fft_mag[i];
}

void HAL_DFSDM_FilterRegConvHalfCpltCallback(DFSDM_Filter_HandleTypeDef *hdfsdm_filter) {
  DmaRecHalfBuffCplt = 1;
}
void HAL_DFSDM_FilterRegConvCpltCallback(DFSDM_Filter_HandleTypeDef *hdfsdm_filter) {
  DmaRecBuffCplt = 1;
}
/*USER CODE END 4*/
/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  * where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
