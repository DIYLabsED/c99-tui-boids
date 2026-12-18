/*	Classic boid algorithm, implemented in C, rendered to the terminal
 *	Note: only compiles on POSIX systems because I can't be bothered to add win support
 *
 *	Written by DIY Labs. Licensed under the MIT license.
 *
 */


#include <stdio.h>
#include <stdint.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <assert.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>
#include <math.h>


typedef struct{
	float px, py;
	float vx, vy;
} boid_t;

typedef struct{
	float width, height;
	uint32_t num_boids;
	boid_t *boids;
} world_t;

typedef struct{
	uint16_t cols, rows;
	char (*buf)[16];	// hack to get fancy UTF-8 arrows
} term_t;

const char arrows[8][4] = 
{
	"→",
    "↘",
    "↓",
    "↙",
    "←",
    "↖",
    "↑",
    "↗"
};


float float_rand(){
	return (float)rand() / (float)RAND_MAX;
}

float rand_range(float min, float max){
	return min + float_rand() * (max - min);
}

char *get_boid_char(boid_t *boid){

	float angle = atan2(boid->vy, boid->vx);
	float shifted = angle + (float)(M_PI / 8.0f);
	if(shifted < 0.0f) shifted += (float)(2.0f * M_PI);

	int sector = (int)(shifted / (float)(M_PI / 4.0f)) % 8;

	return arrows[sector];

}

void term_clear(term_t *t){

	size_t total = t->cols * t->rows;
	for(size_t i = 0; i < total; i++){
		t->buf[i][0] = ' ';
		t->buf[i][1] = '\0';		
	}

}

void term_draw(term_t *t, uint16_t col, uint16_t row, char *glyph){

	char *cell = t->buf[row * t->cols + col];
	snprintf(cell, sizeof(t->buf[0]), "%s", glyph);

}

void term_render(term_t *t){

	printf("\033[H");	// move cursor to topleft

	for(uint16_t r = 0; r < t->rows; r++){
		for(uint16_t c = 0; c < t->cols; c++){
			fputs(t->buf[r * t->cols + c], stdout);
		}
		if(r < t->rows - 1) putchar('\n');
	}	

	fflush(stdout);

}

void world_init(world_t *world, uint16_t term_rows, uint16_t term_cols, float boid_percent){

	world->width = term_cols;
	world->height = term_rows * 2;	// term characters are about twice as tall as they are wide
	world->num_boids = (term_rows * term_cols) * boid_percent;
	world->boids = malloc(sizeof(boid_t) * world->num_boids);

	for(uint32_t i = 0; i < world->num_boids; i++){
		
		world->boids[i].px = float_rand() * world->width;
		world->boids[i].py = float_rand() * world->height;
		world->boids[i].vx = rand_range(-10.0f, 10.0f);
		world->boids[i].vy = rand_range(-10.0f, 10.0f);

	}

}

void world_update(world_t *world, float dt){

	const float neighbor_radius = 4.0f;
	const float personal_space = 2.0f;
	const float min_speed = 20.0f;
	const float max_speed = 30.0f;
	const float edge_margin = 30.0f;

	const float seperation_weight = 16.0f;
	const float alignment_weight = 5.0f;
	const float cohesion_weight = 1.5f;
	const float edge_weight = 100.0f;

	const float dont_div_by_zero = 0.0001f;

	for(uint32_t i = 0; i < world->num_boids; i++){

		boid_t *boid = &world->boids[i];

		float sep_x = 0.0f, sep_y = 0.0f;
		float sum_vx = 0.0f, sum_vy = 0.0f;
		float sum_px = 0.0f, sum_py = 0.0f;
		uint32_t neighbor_count = 0;

		for(uint32_t j = 0; j < world->num_boids; j++){		// stupidly inefficient but works as a prototype

			if(i == j) continue;

			boid_t *other = &world->boids[j];
			float dx = other->px - boid->px;
			float dy = other->py - boid->py;
			float dist = sqrtf(dx * dx + dy * dy);

			if(dist > dont_div_by_zero && dist < neighbor_radius){

				neighbor_count++;

				// alignment
				sum_vx += other->vx;
				sum_vy += other->vy;

				// cohesion
				sum_px += other->px;
				sum_py += other->py;

				// seperation
				if(dist < personal_space){
					
					float overlap = personal_space - dist;
					sep_x -= dx * overlap;
					sep_y -= dy * overlap;

				}

			}

		}

		// seperation
		float accel_x = sep_x * seperation_weight;
		float accel_y = sep_y * seperation_weight;

		if(neighbor_count > 0){

			float count_f = (float)neighbor_count;

			// alignment
			float avg_vx = sum_vx / count_f;
			float avg_vy = sum_vy / count_f;
			accel_x += (avg_vx - boid->vx) * alignment_weight;
			accel_y += (avg_vy - boid->vy) * alignment_weight;

			// cohesion
			float center_x = sum_px / count_f;
			float center_y = sum_py / count_f;
			accel_x += (center_x - boid->px) * cohesion_weight;
			accel_y += (center_y - boid->py) * cohesion_weight;

		}

		// edge avoidance
		if(boid->px < edge_margin){
			float t = (edge_margin - boid->px) / edge_margin;
			accel_x += t * edge_weight;
		}	
		if(boid->px > world->width - edge_margin){
			float t = (boid->px - (world->width - edge_margin)) / edge_margin;
			accel_x -= t * edge_weight;
		}	

		if(boid->py < edge_margin){
			float t = (edge_margin - boid->py) / edge_margin;
			accel_y += t * edge_weight;
		}	
		if(boid->py > world->height - edge_margin){
			float t = (boid->py - (world->height - edge_margin)) / edge_margin;
			accel_y -= t * edge_weight;
		}	

		boid->vx += accel_x * dt;
		boid->vy += accel_y * dt;

		float speed = sqrtf(boid->vx * boid->vx + boid->vy * boid->vy);

		if(speed > dont_div_by_zero){

			if(speed > max_speed){

				float scale = max_speed / speed;
				boid->vx *= scale;
				boid->vy *= scale;

			}
			else if(speed < min_speed){

				float scale = min_speed / speed;
				boid->vx *= scale;
				boid->vy *= scale;

			}

		}

		boid->px += boid->vx * dt;
		boid->py += boid->vy * dt;

		if(boid->px < 0.0f) boid->px = 0.0f;
		if(boid->px >= world->width) boid->px = world->width - dont_div_by_zero;
		if(boid->py < 0.0f) boid->py = 0.0f;
		if(boid->py >= world->height) boid->py = world->height - dont_div_by_zero;

	}	

}

void world_render(world_t *world, term_t *term){

	term_clear(term);

	for(uint32_t i = 0; i < world->num_boids; i++){

		boid_t *b = &world->boids[i];
		int col = (int)b->px;
		int row = (int)(b->py / 2);
		term_draw(term, col, row, get_boid_char(b));

	}

	if(world->num_boids > 0){

		boid_t *last = &world->boids[world->num_boids - 1];
		int col = (int)last->px;
		int row = (int)(last->py / 2);
		char colored[16];
		snprintf(colored, sizeof(colored), "\033[7m%s\033[0m", get_boid_char(last));
		term_draw(term, col, row, colored);

	}

	term_render(term);

}

int main(){

	srand(time(NULL));
	printf("\033[2J\033[?25l");		// clear term, hide cursor

	struct winsize w;
	assert(ioctl(STDOUT_FILENO, TIOCGWINSZ, &w) != -1);

	term_t term;
	term.cols = w.ws_col;
	term.rows = w.ws_row;
	term.buf = malloc(term.cols * term.rows * sizeof(*term.buf));

	world_t world;
	world_init(&world, term.rows, term.cols, 0.3f);

	const float target_fps = 30.0f;
	const float dt = 1.0f / target_fps;
	const useconds_t frame_delay = (useconds_t)(1000000.0f / target_fps);

	while(1){

		world_update(&world, dt);
		world_render(&world, &term);
		usleep(frame_delay);

	}

	free(world.boids);
	free(term.buf);
	printf("\033[?25h");		// show cursor
	return 0;

}